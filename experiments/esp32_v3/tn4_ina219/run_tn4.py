#!/usr/bin/env python3
"""TN4 runner on Jetson (inside container with LiDAR + RF2O + /dev/esp32).

Env vars:
  TN4_CASE      : CHECK | A1..A3 | B1..B3 | C1..C3 | OC1..
  TN4_OC_MA     : overcurrent limit mA for OC* cases (default 600)
  TN4_OC_MS     : overcurrent continuous duration ms for OC* cases (default 200)
  TN4_OC_MODE   : forward | reverse_step | left (default forward)
  TN4_MIN_CLEAR : optional override for preflight directional clearance (m)
"""
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import serial

TRIAL_ROOT = Path(os.environ.get("TN4_ROOT", "/trial"))
SERIAL_PORT = os.environ.get("TN4_PORT", "/dev/esp32")
BAUD = 230400
PERIOD = 0.05  # 20 Hz command loop

ZERO = (0, 0, 0, 0)
FORWARD = (120, 120, 120, 120)
REVERSE = (-120, -120, -120, -120)
LEFT = (-120, 120, 120, -120)

STOP_OBSTACLE_M = 0.35
STOP_ANY_M = 0.20


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def scan_clearances(scan):
    nearest = {"forward": math.inf, "reverse": math.inf, "left": math.inf, "right": math.inf, "any": math.inf}
    for i, v in enumerate(scan.ranges):
        if not math.isfinite(v) or v < scan.range_min or v > scan.range_max:
            continue
        # LiDAR mount: x=0.06, y=0, yaw=pi
        a = scan.angle_min + i * scan.angle_increment + math.pi
        x = 0.06 + v * math.cos(a)
        y = v * math.sin(a)
        if abs(x) <= 0.15 and abs(y) <= 0.17:
            continue
        edge_dist = math.hypot(max(0.0, abs(x) - 0.14), max(0.0, abs(y) - 0.16))
        if edge_dist < nearest["any"]:
            nearest["any"] = edge_dist
        if abs(y) <= 0.24:
            if x > 0.14:
                nearest["forward"] = min(nearest["forward"], x - 0.14)
            elif x < -0.14:
                nearest["reverse"] = min(nearest["reverse"], -x - 0.14)
        if abs(x) <= 0.24:
            if y > 0.16:
                nearest["left"] = min(nearest["left"], y - 0.16)
            elif y < -0.16:
                nearest["right"] = min(nearest["right"], -y - 0.16)
    return nearest


class TN4Node(Node):
    def __init__(self):
        super().__init__("tn4_ina219_runner")
        self.scan_msg = None
        self.scan_mono = 0.0
        self.scan_count = 0
        self.odom_msg = None
        self.odom_mono = 0.0
        self.odom_rows = []
        self.recording = False
        self.phase = "init"
        self.trial_t0 = 0.0
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Odometry, "/odom_lidar", self._on_odom, 10)

    def _on_scan(self, msg):
        self.scan_msg = msg
        self.scan_mono = time.monotonic()
        self.scan_count += 1

    def _on_odom(self, msg):
        now = time.monotonic()
        self.odom_msg = msg
        self.odom_mono = now
        if self.recording:
            p = msg.pose.pose.position
            yaw = yaw_from_quat(msg.pose.pose.orientation)
            tw = msg.twist.twist
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.odom_rows.append((
                now, now - self.trial_t0, stamp, self.phase,
                p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z
            ))


def build_plan(case_name):
    if case_name.startswith("A"):
        return [("before", 2.0, ZERO), ("forward", 1.5, FORWARD), ("after", 3.0, ZERO)], ["forward"]
    if case_name.startswith("B"):
        return [("before", 2.0, ZERO), ("forward", 1.0, FORWARD), ("reverse", 1.0, REVERSE), ("after", 3.0, ZERO)], ["forward"]
    if case_name.startswith("C"):
        return [("before", 2.0, ZERO), ("left", 1.5, LEFT), ("after", 3.0, ZERO)], ["left"]
    if case_name.startswith("OC"):
        oc_mode = os.environ.get("TN4_OC_MODE", "forward")
        if oc_mode == "reverse_step":
            return [("before", 1.5, ZERO), ("forward", 0.8, FORWARD), ("reverse", 1.2, REVERSE), ("after", 2.5, ZERO)], ["forward"]
        if oc_mode == "left":
            return [("before", 1.5, ZERO), ("left", 1.5, LEFT), ("after", 2.5, ZERO)], ["left"]
        return [("before", 1.5, ZERO), ("forward", 1.5, FORWARD), ("after", 2.5, ZERO)], ["forward"]
    raise ValueError(f"Unknown TN4_CASE: {case_name}")


def open_serial():
    ser = serial.Serial()
    ser.port = SERIAL_PORT
    ser.baudrate = BAUD
    ser.timeout = 0.0
    ser.write_timeout = 0.1
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def main():
    case_name = os.environ.get("TN4_CASE", "CHECK").strip()
    is_oc = case_name.startswith("OC")
    oc_ma = int(os.environ.get("TN4_OC_MA", "600")) if is_oc else 0
    oc_ms = int(os.environ.get("TN4_OC_MS", "200"))

    rclpy.init()
    node = TN4Node()
    ser = open_serial()
    rx_buf = bytearray()
    seq = 1

    state = {
        "ready": None,
        "oc_cfg": None,
        "last_rx_mono": 0.0,
        "last_s": None,
        "last_i": None,
        "last_t": None,
        "fault": 0,
        "stby": 0,
        "bus_mV": 0,
        "current_mA": 0,
        "flags": 0,
        "pwm": [0, 0, 0, 0],
    }

    serial_rows = []
    recording_serial = False
    trial_t0 = 0.0

    def send_raw(text):
        ser.write((text + "\n").encode("ascii"))
        now = time.monotonic()
        if recording_serial:
            serial_rows.append((now, now - trial_t0, node.phase, "tx", text))

    def send_pwm(vals):
        nonlocal seq
        cmd = f"P,{seq},{vals[0]},{vals[1]},{vals[2]},{vals[3]}"
        seq += 1
        send_raw(cmd)
        return cmd

    def pump(until_mono):
        while True:
            rclpy.spin_once(node, timeout_sec=0.002)
            data = ser.read(4096)
            if data:
                rx_buf.extend(data)
                while b"\n" in rx_buf:
                    idx = rx_buf.index(b"\n")
                    raw = bytes(rx_buf[:idx]).decode("utf-8", errors="replace").strip()
                    del rx_buf[:idx + 1]
                    if not raw:
                        continue
                    now = time.monotonic()
                    state["last_rx_mono"] = now
                    if recording_serial:
                        serial_rows.append((now, now - trial_t0, node.phase, "rx", raw))
                    parts = raw.split(",")
                    tag = parts[0]
                    if tag == "READY":
                        state["ready"] = raw
                    elif tag == "OC_CFG":
                        state["oc_cfg"] = raw
                    elif tag == "I" and len(parts) >= 10:
                        state["last_i"] = parts
                        state["bus_mV"] = int(parts[3])
                        state["current_mA"] = int(parts[4])
                        state["stby"] = int(parts[5])
                        state["fault"] = int(parts[6])
                    elif tag == "T" and len(parts) >= 12:
                        state["last_t"] = parts
                        state["pwm"] = [int(parts[3]), int(parts[4]), int(parts[5]), int(parts[6])]
                        state["bus_mV"] = int(parts[8])
                        state["current_mA"] = int(parts[9])
                        state["stby"] = int(parts[10])
                        state["fault"] = int(parts[11])
                    elif tag == "S" and len(parts) >= 12:
                        state["last_s"] = parts
                        state["flags"] = int(parts[2])
                        state["bus_mV"] = int(parts[5])
                        state["current_mA"] = int(parts[6])
                        state["fault"] = int(parts[11])
            if time.monotonic() >= until_mono:
                break

    try:
        # 1. Wait for ESP32 READY & INA valid & LiDAR scans
        t_start = time.monotonic()
        next_q = t_start + 0.3
        next_z = t_start + 0.5
        while time.monotonic() - t_start < 6.0:
            now = time.monotonic()
            if now >= next_q:
                send_raw("?")
                next_q = now + 0.6
            if now >= next_z:
                send_pwm(ZERO)
                next_z = now + 0.1
            pump(now + 0.02)
            if state["ready"] and state["last_i"] and state["bus_mV"] >= 5000 and node.scan_count >= 5 and node.odom_msg is not None:
                break

        if not state["ready"]:
            raise RuntimeError("No READY from ESP32")
        if not state["last_i"] or state["bus_mV"] < 5000:
            raise RuntimeError(f"INA219 not ready: bus_mV={state['bus_mV']}")
        if node.scan_msg is None:
            raise RuntimeError("No /scan from LiDAR")

        # Sample 10 scans for stable clearance estimate
        min_cl = {"forward": math.inf, "reverse": math.inf, "left": math.inf, "right": math.inf, "any": math.inf}
        for _ in range(10):
            pump(time.monotonic() + 0.12)
            cl = scan_clearances(node.scan_msg)
            for k in min_cl:
                min_cl[k] = min(min_cl[k], cl[k])
            send_pwm(ZERO)

        cl_out = {k: (round(v, 3) if math.isfinite(v) else None) for k, v in min_cl.items()}
        print("PRECHECK", json.dumps({
            "case": case_name,
            "ready": state["ready"],
            "flags": state["flags"],
            "bus_mV": state["bus_mV"],
            "current_mA": state["current_mA"],
            "stby": state["stby"],
            "fault": state["fault"],
            "clearance_m": cl_out,
        }), flush=True)

        if case_name == "CHECK":
            return

        if state["fault"] != 0:
            raise RuntimeError(f"ESP32 already in fault={state['fault']} before start")

        plan, check_dirs = build_plan(case_name)
        default_min = {"A": 1.05, "B": 0.70, "C": 0.85}.get(case_name[0], 0.70)
        min_req = float(os.environ.get("TN4_MIN_CLEAR", str(default_min)))
        for d in check_dirs:
            if min_cl[d] < min_req:
                raise RuntimeError(f"Insufficient clearance in '{d}': {min_cl[d]:.3f} m < {min_req:.3f} m")

        # Configure overcurrent limit (0 for A/B/C, oc_ma for OC*)
        state["oc_cfg"] = None
        for _ in range(5):
            send_raw(f"O,{oc_ma},{oc_ms}")
            pump(time.monotonic() + 0.1)
            if state["oc_cfg"] == f"OC_CFG,{oc_ma},{oc_ms}":
                break
        if state["oc_cfg"] != f"OC_CFG,{oc_ma},{oc_ms}":
            raise RuntimeError(f"Failed to configure OC_CFG: got {state['oc_cfg']}")

        utc_tag = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        out_dir = TRIAL_ROOT / f"{case_name}_{utc_tag}"
        out_dir.mkdir(parents=True, exist_ok=False)

        bag_log = (out_dir / "bag_record.log").open("w")
        bag = subprocess.Popen(
            ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(out_dir / "bag"),
             "/odom_lidar", "/scan", "/tf", "/tf_static"],
            stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        time.sleep(1.0)

        trial_t0 = time.monotonic()
        node.trial_t0 = trial_t0
        node.odom_rows.clear()
        serial_rows.clear()
        node.recording = True
        recording_serial = True

        status = "ok"
        abort_reason = None
        phase_events = []
        oc_event = None
        jetson_oc_latched = False

        try:
            tick = 0
            for phase_name, duration_s, vals in plan:
                if jetson_oc_latched:
                    break
                node.phase = phase_name
                phase_events.append({"phase": phase_name, "t_mono": time.monotonic(), "t_rel": time.monotonic() - trial_t0, "cmd": list(vals)})
                print(f"PHASE {phase_name} {vals} ({duration_s}s)", flush=True)
                steps = round(duration_s / PERIOD)
                for _ in range(steps):
                    due = trial_t0 + tick * PERIOD
                    tick += 1
                    pump(due)
                    now = time.monotonic()
                    # Health & safety checks
                    if now - node.scan_mono > 0.6:
                        raise RuntimeError("LiDAR scan timeout")
                    if now - state["last_rx_mono"] > 0.35:
                        raise RuntimeError("ESP32 serial timeout")

                    if is_oc and state["fault"] == 2:
                        jetson_oc_latched = True
                        oc_event = {
                            "t_mono": now,
                            "t_rel": now - trial_t0,
                            "phase": phase_name,
                            "fault": state["fault"],
                            "stby": state["stby"],
                            "bus_mV": state["bus_mV"],
                            "current_mA": state["current_mA"],
                            "pwm": list(state["pwm"]),
                        }
                        print("OC_LATCHED_DETECTED", json.dumps(oc_event), flush=True)
                        break

                    if not is_oc and state["fault"] != 0:
                        raise RuntimeError(f"Unexpected ESP32 fault={state['fault']}")

                    if phase_name in ("forward", "reverse", "left"):
                        cl = scan_clearances(node.scan_msg)
                        if cl[phase_name] < STOP_OBSTACLE_M:
                            raise RuntimeError(f"Obstacle in {phase_name}: {cl[phase_name]:.3f} m < {STOP_OBSTACLE_M} m")
                        if cl["any"] < STOP_ANY_M:
                            raise RuntimeError(f"Near-body obstacle: {cl['any']:.3f} m < {STOP_ANY_M} m")

                    send_pwm(vals)

            # If OC latched, Jetson MUST hold command 0 for 2.5 s to prove latch behavior until reset
            if jetson_oc_latched:
                node.phase = "latched_hold_zero"
                phase_events.append({"phase": "latched_hold_zero", "t_mono": time.monotonic(), "t_rel": time.monotonic() - trial_t0, "cmd": [0, 0, 0, 0]})
                print("PHASE latched_hold_zero (2.5s) — Jetson holding P=0 until reset", flush=True)
                hold_end = time.monotonic() + 2.5
                while time.monotonic() < hold_end:
                    send_pwm(ZERO)
                    pump(time.monotonic() + PERIOD)
        except Exception as exc:
            status = "aborted"
            abort_reason = str(exc)
            print("ABORT:", abort_reason, flush=True)
            node.phase = "abort_stop"
            for _ in range(15):
                send_pwm(ZERO)
                pump(time.monotonic() + PERIOD)
        finally:
            # Always send stop commands before closing
            for _ in range(5):
                send_pwm(ZERO)
                pump(time.monotonic() + 0.04)
            node.recording = False
            recording_serial = False
            try:
                os.killpg(os.getpgid(bag.pid), signal.SIGINT)
                bag.wait(timeout=5)
            except Exception:
                bag.kill()
            bag_log.close()

        # Write CSVs and summary
        with (out_dir / "serial.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "phase", "direction", "line"])
            w.writerows(serial_rows)
        with (out_dir / "odom.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "stamp", "phase", "x", "y", "yaw", "vx", "vy", "wz"])
            w.writerows(node.odom_rows)

        summary = {
            "case": case_name,
            "dir": out_dir.name,
            "status": status,
            "abort_reason": abort_reason,
            "oc_limit_ma": oc_ma,
            "oc_trip_ms": oc_ms,
            "oc_mode": os.environ.get("TN4_OC_MODE", "forward") if is_oc else None,
            "oc_latched": jetson_oc_latched,
            "oc_event": oc_event,
            "preflight_clearance_m": cl_out,
            "phases": phase_events,
            "serial_rows": len(serial_rows),
            "odom_rows": len(node.odom_rows),
        }
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"RESULT {out_dir} {status} {abort_reason}", flush=True)
        if status != "ok":
            sys.exit(2)
    finally:
        try:
            for _ in range(3):
                ser.write(b"P,999999,0,0,0,0\n")
                time.sleep(0.02)
            ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
