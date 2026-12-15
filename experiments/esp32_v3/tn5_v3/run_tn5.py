#!/usr/bin/env python3
"""TN5 runner via /cmd_vel + mecanum_bridge V3 + LiDAR RF2O.

Env vars:
  TN5_CASE      : CHECK | SPIN_L1..L3 | SPIN_R1..R3 | SQ1..SQ3
  TN5_SIDE_M    : square side length in meters (default 0.70)
  TN5_MIN_CLEAR : optional preflight clearance override (m)
"""
import csv
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

TRIAL_ROOT = Path(os.environ.get("TN5_ROOT", "/trial"))
PERIOD = 0.05  # 20 Hz /cmd_vel
ZERO = (0.0, 0.0, 0.0)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def local_pose(pose, origin):
    dx_w = pose[0] - origin[0]
    dy_w = pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx_w + s * dy_w, -s * dx_w + c * dy_w, wrap_angle(pose[2] - origin[2]))


def mean_pose(poses):
    x = statistics.mean(p[0] for p in poses)
    y = statistics.mean(p[1] for p in poses)
    yaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    return (x, y, yaw)


def scan_clearances(scan):
    nearest = {"forward": math.inf, "reverse": math.inf, "left": math.inf, "right": math.inf, "any": math.inf}
    for i, v in enumerate(scan.ranges):
        if not math.isfinite(v) or v < scan.range_min or v > scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment + math.pi
        x = 0.06 + v * math.cos(a)
        y = v * math.sin(a)
        if abs(x) <= 0.15 and abs(y) <= 0.17:
            continue
        edge = math.hypot(max(0.0, abs(x) - 0.14), max(0.0, abs(y) - 0.16))
        if edge < nearest["any"]:
            nearest["any"] = edge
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


class TN5Node(Node):
    def __init__(self):
        super().__init__("tn5_runner")
        cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", cmd_qos)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Odometry, "/odom_lidar", self._on_odom, 10)
        self.create_subscription(String, "/mecanum/status", self._on_status, 20)
        self.create_subscription(String, "/mecanum/sensors", self._on_sensors, 20)

        self.scan_msg = None
        self.scan_mono = 0.0
        self.scan_count = 0

        self.odom_msg = None
        self.odom_mono = 0.0
        self.odom_pose = None
        self.odom_twist = (0.0, 0.0, 0.0)

        self.status_mono = 0.0
        self.last_status = None
        self.sensor_mono = 0.0
        self.last_sensor = None
        self.flags = 0
        self.bus_mV = 0
        self.current_mA = 0
        self.fault = 0

        self.recording = False
        self.phase = "init"
        self.t0 = 0.0
        self.odom_rows = []
        self.cmd_rows = []
        self.status_rows = []
        self.sensor_rows = []

    def _on_scan(self, msg):
        self.scan_msg = msg
        self.scan_mono = time.monotonic()
        self.scan_count += 1

    def _on_odom(self, msg):
        now = time.monotonic()
        self.odom_msg = msg
        self.odom_mono = now
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.odom_pose = (p.x, p.y, yaw)
        self.odom_twist = (tw.linear.x, tw.linear.y, tw.angular.z)
        if self.recording:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.odom_rows.append((
                now, now - self.t0, stamp, self.phase,
                p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z,
            ))

    def _on_status(self, msg):
        now = time.monotonic()
        self.status_mono = now
        self.last_status = msg.data
        if self.recording:
            self.status_rows.append((now, now - self.t0, self.phase, msg.data))

    def _on_sensors(self, msg):
        now = time.monotonic()
        self.sensor_mono = now
        self.last_sensor = msg.data
        parts = msg.data.split(",")
        if len(parts) == 12 and parts[0] == "S":
            self.flags = int(parts[2])
            self.bus_mV = int(parts[5])
            self.current_mA = int(parts[6])
            self.fault = int(parts[11])
        if self.recording:
            self.sensor_rows.append((now, now - self.t0, self.phase, msg.data))

    def publish_cmd(self, cmd):
        msg = Twist()
        msg.linear.x = float(cmd[0])
        msg.linear.y = float(cmd[1])
        msg.angular.z = float(cmd[2])
        self.cmd_pub.publish(msg)
        if self.recording:
            now = time.monotonic()
            self.cmd_rows.append((now, now - self.t0, self.phase, cmd[0], cmd[1], cmd[2]))

    def pump(self, until_mono):
        while True:
            rclpy.spin_once(self, timeout_sec=0.005)
            if time.monotonic() >= until_mono:
                break

    def check_health(self):
        now = time.monotonic()
        if now - self.scan_mono > 1.0:
            raise RuntimeError("LiDAR /scan timeout")
        if now - self.odom_mono > 1.0:
            raise RuntimeError("RF2O /odom_lidar timeout")
        if now - self.status_mono > 0.8:
            raise RuntimeError("Bridge /mecanum/status timeout")
        if now - self.sensor_mono > 0.8:
            raise RuntimeError("Bridge /mecanum/sensors timeout")
        if self.fault != 0:
            raise RuntimeError(f"ESP32 fault={self.fault}")

    def burst(self, phase_name, duration_s, cmd=ZERO, check_dir=None):
        self.phase = phase_name
        start = time.monotonic()
        steps = max(1, round(duration_s / PERIOD))
        for i in range(steps):
            self.pump(start + i * PERIOD)
            self.check_health()
            if cmd != ZERO:
                cl = scan_clearances(self.scan_msg)
                if cl["any"] < 0.18:
                    raise RuntimeError(f"Near-body obstacle: {cl['any']:.3f} m")
                if check_dir and cl[check_dir] < 0.28:
                    raise RuntimeError(f"Obstacle in {check_dir}: {cl[check_dir]:.3f} m")
            self.publish_cmd(cmd)
        self.pump(start + steps * PERIOD)


def main():
    case_name = os.environ.get("TN5_CASE", "CHECK").strip()
    side_m = float(os.environ.get("TN5_SIDE_M", "0.70"))

    rclpy.init()
    node = TN5Node()

    try:
        # Wait for all topics
        t_wait = time.monotonic()
        while time.monotonic() - t_wait < 6.0:
            node.pump(time.monotonic() + 0.05)
            node.publish_cmd(ZERO)
            if (node.scan_count >= 5 and node.odom_pose is not None
                    and node.last_status is not None and node.last_sensor is not None):
                break
        node.check_health()

        min_cl = {"forward": math.inf, "reverse": math.inf, "left": math.inf, "right": math.inf, "any": math.inf}
        for _ in range(10):
            node.pump(time.monotonic() + 0.1)
            node.publish_cmd(ZERO)
            cl = scan_clearances(node.scan_msg)
            for k in min_cl:
                min_cl[k] = min(min_cl[k], cl[k])
        cl_out = {k: (round(v, 3) if math.isfinite(v) else None) for k, v in min_cl.items()}
        print("PRECHECK", json.dumps({
            "case": case_name,
            "flags": node.flags,
            "bus_mV": node.bus_mV,
            "current_mA": node.current_mA,
            "fault": node.fault,
            "clearance_m": cl_out,
        }), flush=True)

        if case_name == "CHECK":
            return

        if node.flags != 7:
            raise RuntimeError(f"Sensors not ready: flags={node.flags}")

        is_spin = case_name.startswith("SPIN_")
        is_sq = case_name.startswith("SQ")
        if not (is_spin or is_sq):
            raise RuntimeError(f"Unknown TN5_CASE: {case_name}")

        if is_spin:
            req_any = float(os.environ.get("TN5_MIN_CLEAR", "0.22"))
            if min_cl["any"] < req_any:
                raise RuntimeError(f"Insufficient clearance for spin: any={min_cl['any']:.3f} m < {req_any:.3f} m")
        else:
            req_sq = float(os.environ.get("TN5_MIN_CLEAR", "1.00"))
            for d in ("forward", "left"):
                if min_cl[d] < req_sq:
                    raise RuntimeError(f"Insufficient clearance for square in '{d}': {min_cl[d]:.3f} m < {req_sq:.3f} m")

        utc_tag = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        out_dir = TRIAL_ROOT / f"{case_name}_{utc_tag}"
        out_dir.mkdir(parents=True, exist_ok=False)

        bag_log = (out_dir / "bag_record.log").open("w")
        bag = subprocess.Popen(
            ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(out_dir / "bag"),
             "/cmd_vel", "/odom_lidar", "/scan", "/tf", "/tf_static",
             "/mecanum/status", "/mecanum/sensors"],
            stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        t_bag = time.monotonic() + 1.0
        while time.monotonic() < t_bag:
            node.publish_cmd(ZERO)
            node.pump(time.monotonic() + 0.05)

        node.t0 = time.monotonic()
        node.odom_rows.clear()
        node.cmd_rows.clear()
        node.status_rows.clear()
        node.sensor_rows.clear()
        node.recording = True

        status = "ok"
        abort_reason = None
        extra = {}

        try:
            if is_spin:
                direction = 1.0 if "_L" in case_name else -1.0
                wz_cmd = direction * 0.50
                print(f"PHASE before (2.0s)", flush=True)
                node.burst("before", 2.0, ZERO)
                print(f"PHASE spin wz={wz_cmd:+.2f} rad/s (12.57s)", flush=True)
                node.burst("spin", 12.57, (0.0, 0.0, wz_cmd))
                print(f"PHASE after (3.0s)", flush=True)
                node.burst("after", 3.0, ZERO)
            else:
                # 0.70 m square via /cmd_vel with RF2O corner tracking
                corners = [
                    (side_m, 0.0, 0, +1.0, "forward"),
                    (side_m, side_m, 1, +1.0, "left"),
                    (0.0, side_m, 0, -1.0, "reverse"),
                    (0.0, 0.0, 1, -1.0, "right"),
                ]
                print("PHASE before (2.0s)", flush=True)
                node.burst("before", 2.0, ZERO)
                pre_poses = [(r[4], r[5], r[6]) for r in node.odom_rows if r[3] == "before" and r[1] >= 1.0]
                origin = mean_pose(pre_poses)
                vertices = []
                for idx, (tx, ty, axis, sign, dir_name) in enumerate(corners, 1):
                    node.phase = f"side{idx}"
                    print(f"PHASE side{idx} -> ({tx:.2f}, {ty:.2f}) [{dir_name}]", flush=True)
                    began = time.monotonic()
                    p0 = local_pose(node.odom_pose, origin)
                    best = sign * p0[axis]
                    last_prog = began
                    for step in range(220):  # max 11 s per edge
                        node.pump(began + step * PERIOD)
                        node.check_health()
                        x, y, yaw = local_pose(node.odom_pose, origin)
                        target_pt = (tx, ty)
                        actual = (x, y)
                        remaining = sign * (target_pt[axis] - actual[axis])
                        vx_b, vy_b, _ = node.odom_twist
                        c, s = math.cos(yaw), math.sin(yaw)
                        v_world = (c * vx_b - s * vy_b, s * vx_b + c * vy_b)
                        k_brake = 0.35 if axis == 0 else 0.22
                        braking = 0.020 + k_brake * max(0.0, sign * v_world[axis])
                        if remaining <= braking:
                            break
                        prog = sign * actual[axis]
                        if prog > best + 0.005:
                            best = prog
                            last_prog = time.monotonic()
                        if time.monotonic() - last_prog > 2.2:
                            raise RuntimeError(f"Stalled on side{idx} (rem={remaining:.3f}m)")

                        cross = target_pt[1 - axis] - actual[1 - axis]
                        corr = 0.0 if abs(cross) < 0.012 else max(-0.08, min(0.08, 1.0 * cross))
                        spd = sign * min(0.20, max(0.11, 0.85 * remaining))
                        wx, wy = (spd, corr) if axis == 0 else (corr, spd)
                        wz = 0.0 if abs(yaw) < 0.025 else max(-0.14, min(0.14, -1.2 * yaw))
                        # World to body frame
                        cmd = (c * wx + s * wy, -s * wx + c * wy, wz)

                        cl = scan_clearances(node.scan_msg)
                        if cl["any"] < 0.18:
                            raise RuntimeError(f"Near-body obstacle on side{idx}: {cl['any']:.3f} m")
                        if cl[dir_name] < 0.28:
                            raise RuntimeError(f"Obstacle in {dir_name} on side{idx}: {cl[dir_name]:.3f} m")
                        node.publish_cmd(cmd)
                    else:
                        raise RuntimeError(f"Timeout on side{idx}")

                    rest_phase = "after" if idx == 4 else f"rest{idx}"
                    rest_dur = 3.0 if idx == 4 else 1.5
                    print(f"PHASE {rest_phase} ({rest_dur}s)", flush=True)
                    node.burst(rest_phase, rest_dur, ZERO)
                    settled = [(r[4], r[5], r[6]) for r in node.odom_rows if r[3] == rest_phase][-8:]
                    mp = local_pose(mean_pose(settled), origin)
                    vtx = {
                        "index": idx, "target": [tx, ty],
                        "x_m": mp[0], "y_m": mp[1], "yaw_deg": math.degrees(mp[2]),
                        "pos_err_cm": math.hypot(mp[0] - tx, mp[1] - ty) * 100.0,
                    }
                    vertices.append(vtx)
                    print("CORNER", json.dumps(vtx), flush=True)
                extra["origin"] = list(origin)
                extra["side_m"] = side_m
                extra["vertices"] = vertices
        except Exception as exc:
            status = "aborted"
            abort_reason = str(exc)
            print("ABORT:", abort_reason, flush=True)
            node.phase = "abort_stop"
            for _ in range(15):
                node.publish_cmd(ZERO)
                node.pump(time.monotonic() + PERIOD)
        finally:
            for _ in range(5):
                node.publish_cmd(ZERO)
                node.pump(time.monotonic() + 0.04)
            node.recording = False
            try:
                os.killpg(os.getpgid(bag.pid), signal.SIGINT)
                bag.wait(timeout=5)
            except Exception:
                bag.kill()
            bag_log.close()

        # Save CSVs & summary
        with (out_dir / "odom.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "stamp", "phase", "x", "y", "yaw", "vx", "vy", "wz"])
            w.writerows(node.odom_rows)
        with (out_dir / "cmd.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "phase", "vx", "vy", "wz"])
            w.writerows(node.cmd_rows)
        with (out_dir / "status.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "phase", "line"])
            w.writerows(node.status_rows)
        with (out_dir / "sensors.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "elapsed_s", "phase", "line"])
            w.writerows(node.sensor_rows)

        summary = {
            "case": case_name,
            "dir": out_dir.name,
            "status": status,
            "abort_reason": abort_reason,
            "preflight_clearance_m": cl_out,
            "odom_rows": len(node.odom_rows),
            "cmd_rows": len(node.cmd_rows),
            "sensor_rows": len(node.sensor_rows),
            **extra,
        }
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"RESULT {out_dir} {status} {abort_reason}", flush=True)
        if status != "ok":
            sys.exit(2)
    finally:
        try:
            for _ in range(3):
                node.publish_cmd(ZERO)
                time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
