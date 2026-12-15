#!/usr/bin/env python3
"""V3 ESP32 motor bridge with real-time /scan freshness, TF freshness, and obstacle safety interlock
for Nav2 experiments TN1-TN5."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import serial
import tf2_ros

PORT = "/dev/esp32"
BAUD = 115200
SCAN_TIMEOUT_S = 0.45
TF_TIMEOUT_S = 0.70
CMD_TIMEOUT_S = 0.35
AHEAD_STOP_M = 0.14   # hard collision stop from front bumper edge (0.14 m from center)
ANY_STOP_M = 0.10     # hard near-body stop from rectangular envelope


def scan_edge_clearance(scan):
    """Exact minimum distance from robot rectangular envelope ([-0.14..0.14] x [-0.16..0.16])
    to any scan point, plus forward corridor clearance."""
    min_any = math.inf
    min_fwd = math.inf
    for i, v in enumerate(scan.ranges):
        if not math.isfinite(v) or v < scan.range_min or v > scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment + math.pi
        x = 0.06 + v * math.cos(a)
        y = v * math.sin(a)
        dx = max(0.0, abs(x) - 0.14)
        dy = max(0.0, abs(y) - 0.16)
        if dx == 0.0 and dy == 0.0:
            continue  # inside chassis footprint (sensor noise/mount)
        d = math.hypot(dx, dy)
        if d < min_any:
            min_any = d
        if x > 0.14 and abs(y) <= 0.18:
            if (x - 0.14) < min_fwd:
                min_fwd = x - 0.14
    return min_any, min_fwd


class Nav2SafetyBridge(Node):
    def __init__(self):
        super().__init__("nav2_safety_bridge")
        self.ser = serial.Serial()
        self.ser.port = PORT
        self.ser.baudrate = BAUD
        self.ser.timeout = 0.0
        self.ser.write_timeout = 0.08
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

        self.buf = bytearray()
        self.seq = 1
        self.ready = False
        self.esp_flags = 0
        self.esp_bus_mV = 0
        self.esp_cur_mA = 0
        self.esp_wz = 0.0
        self.esp_pwm = [0, 0, 0, 0]
        self.esp_fault = 0
        self.last_esp_rx = 0.0

        self._handshake()

        self.armed = False
        self.latched_reason = None
        self.cmd_in = (0.0, 0.0, 0.0)
        self.cmd_in_mono = -math.inf
        self.scan_mono = -math.inf
        self.min_any_m = math.inf
        self.min_fwd_m = math.inf
        self.tf_ok = False
        self.tf_age_s = math.inf
        self.tf_pose = None
        self.last_cmd_out = (0.0, 0.0, 0.0)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Twist, "/nav2_follow_cmd", self._on_cmd, 5)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, "/exp/arm", self._on_arm, 5)
        self.state_pub = self.create_publisher(String, "/exp/bridge_state", 20)
        self.sensor_pub = self.create_publisher(String, "/mecanum/sensors", 20)
        self.status_pub = self.create_publisher(String, "/mecanum/status", 20)
        self.create_timer(0.05, self._tick)
        self.get_logger().info("Nav2SafetyBridge V3 ready (TWIST_V3, 20 Hz).")

    def _read_esp(self):
        chunk = self.ser.read(2048)
        if chunk:
            self.buf.extend(chunk)
        lines = []
        while b"\n" in self.buf:
            idx = self.buf.index(b"\n")
            raw = bytes(self.buf[:idx]).decode("ascii", errors="replace").strip()
            del self.buf[:idx + 1]
            if raw:
                lines.append(raw)
        return lines

    def _send_v(self, vx, vy, wz):
        vx_i = max(-500, min(500, int(round(vx * 1000.0))))
        vy_i = max(-500, min(500, int(round(vy * 1000.0))))
        wz_i = max(-1200, min(1200, int(round(wz * 1000.0))))
        msg = f"V,{self.seq},{vx_i},{vy_i},{wz_i}\n".encode("ascii")
        self.seq = (self.seq + 1) % 1000000000
        self.ser.write(msg)
        self.last_cmd_out = (vx_i * 0.001, vy_i * 0.001, wz_i * 0.001)

    def _handshake(self):
        t0 = time.monotonic()
        next_tx = t0
        while time.monotonic() - t0 < 6.0:
            now = time.monotonic()
            if now >= next_tx:
                if not self.ready:
                    self.ser.write(b"?\n")
                else:
                    self._send_v(0.0, 0.0, 0.0)
                next_tx = now + 0.1
            for ln in self._read_esp():
                self.last_esp_rx = time.monotonic()
                if ln == "READY,MECANUM_TWIST_V3":
                    self.ready = True
                elif ln.startswith("S,"):
                    p = ln.split(",")
                    if len(p) == 12:
                        self.esp_flags = int(p[2])
                        self.esp_wz = int(p[3]) * 0.001
                        self.esp_bus_mV = int(p[5])
                        self.esp_cur_mA = int(p[6])
                        self.esp_pwm = [int(p[7]), int(p[8]), int(p[9]), int(p[10])]
                        self.esp_fault = int(p[11])
            if self.ready and self.esp_flags == 7 and self.esp_fault == 0:
                self._send_v(0.0, 0.0, 0.0)
                return
            time.sleep(0.01)
        raise RuntimeError(f"ESP32 V3 handshake failed (ready={self.ready}, flags={self.esp_flags}, fault={self.esp_fault})")

    def _on_cmd(self, msg):
        if all(math.isfinite(x) for x in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.cmd_in = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_in_mono = time.monotonic()

    def _on_scan(self, msg):
        self.scan_mono = time.monotonic()
        self.min_any_m, self.min_fwd_m = scan_edge_clearance(msg)

    def _on_arm(self, msg):
        want = bool(msg.data)
        if not want:
            self.armed = False
            self.latched_reason = None
            self.cmd_in = (0.0, 0.0, 0.0)
            self._send_v(0.0, 0.0, 0.0)
        else:
            # Explicit re-arm clears previous latch ONLY if scan & TF are currently fresh
            now = time.monotonic()
            scan_fresh = (now - self.scan_mono) < SCAN_TIMEOUT_S
            if scan_fresh and self.tf_ok and self.tf_age_s < TF_TIMEOUT_S and self.esp_fault == 0:
                self.latched_reason = None
                self.armed = True
            else:
                self.armed = False
                self.latched_reason = "REARM_REJECTED_UNHEALTHY"

    def _check_tf(self):
        try:
            tr = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.01))
            now_ns = self.get_clock().now().nanoseconds
            st_ns = tr.header.stamp.sec * 1_000_000_000 + tr.header.stamp.nanosec
            self.tf_age_s = abs(now_ns - st_ns) * 1e-9
            self.tf_ok = self.tf_age_s < TF_TIMEOUT_S
            p, q = tr.transform.translation, tr.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.tf_pose = (p.x, p.y, yaw)
        except Exception:
            self.tf_ok = False
            self.tf_age_s = math.inf

    def _tick(self):
        now = time.monotonic()
        for ln in self._read_esp():
            self.last_esp_rx = now
            if ln.startswith("S,"):
                self.sensor_pub.publish(String(data=ln))
                p = ln.split(",")
                if len(p) == 12:
                    self.esp_flags = int(p[2])
                    self.esp_wz = int(p[3]) * 0.001
                    self.esp_bus_mV = int(p[5])
                    self.esp_cur_mA = int(p[6])
                    self.esp_pwm = [int(p[7]), int(p[8]), int(p[9]), int(p[10])]
                    self.esp_fault = int(p[11])
            elif ln.startswith("T,"):
                self.status_pub.publish(String(data=ln))

        self._check_tf()
        scan_age_s = now - self.scan_mono
        cmd_fresh = (now - self.cmd_in_mono) < CMD_TIMEOUT_S

        out = (0.0, 0.0, 0.0)
        block_reason = None

        if self.esp_fault != 0:
            self.latched_reason = f"ESP_FAULT_{self.esp_fault}"
        elif self.armed and self.latched_reason is None:
            if scan_age_s > SCAN_TIMEOUT_S:
                self.latched_reason = "SCAN_LOSS"
            elif not self.tf_ok or self.tf_age_s > TF_TIMEOUT_S:
                self.latched_reason = "TF_LOSS"
            elif cmd_fresh:
                vx, vy, wz = self.cmd_in
                if self.min_any_m < ANY_STOP_M and (abs(vx) > 1e-3 or abs(vy) > 1e-3):
                    vx, vy = 0.0, 0.0
                    block_reason = "NEAR_BODY_STOP"
                elif vx > 0.0 and self.min_fwd_m < AHEAD_STOP_M:
                    vx = 0.0
                    block_reason = "AHEAD_HARD_STOP"
                out = (vx, vy, wz)

        self._send_v(*out)

        state = {
            "t_mono": now,
            "t_wall": time.time(),
            "armed": self.armed,
            "latched": self.latched_reason,
            "block": block_reason,
            "scan_age_ms": round(scan_age_s * 1000.0, 1) if math.isfinite(scan_age_s) else None,
            "tf_ok": self.tf_ok,
            "tf_age_ms": round(self.tf_age_s * 1000.0, 1) if math.isfinite(self.tf_age_s) else None,
            "min_any_cm": round(self.min_any_m * 100.0, 2) if math.isfinite(self.min_any_m) else None,
            "min_fwd_cm": round(self.min_fwd_m * 100.0, 2) if math.isfinite(self.min_fwd_m) else None,
            "cmd_in": [round(x, 4) for x in self.cmd_in],
            "cmd_out": [round(x, 4) for x in self.last_cmd_out],
            "esp_pwm": self.esp_pwm,
            "esp_bus_mV": self.esp_bus_mV,
            "esp_cur_mA": self.esp_cur_mA,
            "esp_wz": round(self.esp_wz, 4),
            "esp_fault": self.esp_fault,
        }
        self.state_pub.publish(String(data=json.dumps(state)))

    def close(self):
        try:
            for _ in range(4):
                self._send_v(0.0, 0.0, 0.0)
                time.sleep(0.02)
            self.ser.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = Nav2SafetyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
