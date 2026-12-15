#!/usr/bin/env python3
"""Sample live AMCL pose, TF map->base_link, RF2O odom, and LiDAR scan at a checkpoint."""
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
import tf2_ros


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class M02Sampler(Node):
    def __init__(self):
        super().__init__("m02_checkpoint_sampler")
        self.amcl_samples = []
        self.odom_samples = []
        self.tf_samples = []
        self.sensor_samples = []
        self.last_scan = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 20)
        self.create_subscription(Odometry, "/odom_lidar", self._on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(String, "/mecanum/sensors", self._on_sens, 20)
        self.nomotion_cli = self.create_client(Empty, "/request_nomotion_update")

    def _on_amcl(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        cov = list(msg.pose.covariance)
        self.amcl_samples.append({
            "t": time.time(), "x": p.x, "y": p.y, "yaw": yaw,
            "cov_xx": cov[0], "cov_yy": cov[7], "cov_tt": cov[35],
        })

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.odom_samples.append({"t": time.time(), "x": p.x, "y": p.y, "yaw": yaw})

    def _on_scan(self, msg):
        self.last_scan = msg

    def _on_sens(self, msg):
        self.sensor_samples.append({"t": time.time(), "line": msg.data})

    def sample_tf(self):
        try:
            tm = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.05))
            self.tf_samples.append({
                "t": time.time(),
                "x": tm.transform.translation.x,
                "y": tm.transform.translation.y,
                "yaw": yaw_from_quat(tm.transform.rotation),
            })
        except Exception:
            pass


def main():
    label = sys.argv[1]
    out_dir = Path(sys.argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)
    # Optional ground truth: x_true_m y_true_m yaw_true_deg
    gt = None
    if len(sys.argv) >= 6:
        gt = {
            "x_m": float(sys.argv[3]),
            "y_m": float(sys.argv[4]),
            "yaw_deg": float(sys.argv[5]),
        }

    rclpy.init()
    node = M02Sampler()
    try:
        # Trigger 6 nomotion updates so AMCL converges cleanly on current laser scan
        if node.nomotion_cli.wait_for_service(timeout_sec=1.0):
            for _ in range(6):
                fut = node.nomotion_cli.call_async(Empty.Request())
                t_end = time.monotonic() + 0.25
                while time.monotonic() < t_end and not fut.done():
                    rclpy.spin_once(node, timeout_sec=0.02)

        # Clear early samples and record 2.0 s of settled pose
        node.amcl_samples.clear()
        node.tf_samples.clear()
        node.odom_samples.clear()
        t_end = time.monotonic() + 2.0
        next_tf = time.monotonic()
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() >= next_tf:
                node.sample_tf()
                next_tf = time.monotonic() + 0.1
                if node.nomotion_cli.service_is_ready():
                    node.nomotion_cli.call_async(Empty.Request())

        # Prefer TF map->base_link (always fresh) & also report /amcl_pose
        pts = node.amcl_samples if node.amcl_samples else node.tf_samples
        if not pts:
            raise RuntimeError("No AMCL or TF map->base_link pose received")

        def stats(samples):
            if not samples:
                return None
            x = statistics.mean(s["x"] for s in samples)
            y = statistics.mean(s["y"] for s in samples)
            yaw = math.atan2(sum(math.sin(s["yaw"]) for s in samples), sum(math.cos(s["yaw"]) for s in samples))
            res = {"n": len(samples), "x_m": x, "y_m": y, "yaw_deg": math.degrees(yaw)}
            if "cov_xx" in samples[-1]:
                res["std_x_cm"] = math.sqrt(max(0.0, samples[-1]["cov_xx"])) * 100.0
                res["std_y_cm"] = math.sqrt(max(0.0, samples[-1]["cov_yy"])) * 100.0
                res["std_yaw_deg"] = math.degrees(math.sqrt(max(0.0, samples[-1]["cov_tt"])))
            return res

        amcl_st = stats(node.amcl_samples)
        tf_st = stats(node.tf_samples)
        odom_st = stats(node.odom_samples)
        best = amcl_st or tf_st

        err = None
        if gt is not None:
            dx = best["x_m"] - gt["x_m"]
            dy = best["y_m"] - gt["y_m"]
            ep_cm = math.hypot(dx, dy) * 100.0
            epsi_deg = math.degrees(wrap(math.radians(best["yaw_deg"] - gt["yaw_deg"])))
            err = {"dx_cm": dx * 100.0, "dy_cm": dy * 100.0, "ep_cm": ep_cm, "epsi_deg": epsi_deg, "abs_epsi_deg": abs(epsi_deg)}

        out = {
            "label": label,
            "timestamp": time.time(),
            "amcl": amcl_st,
            "tf_map_base": tf_st,
            "odom_rf2o": odom_st,
            "ground_truth": gt,
            "error": err,
            "esp32_last_sensor": node.sensor_samples[-1]["line"] if node.sensor_samples else None,
        }
        (out_dir / f"{label}.json").write_text(json.dumps(out, indent=2) + "\n")
        print("CHECKPOINT", json.dumps(out), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
