#!/usr/bin/env python3
"""M01 continuous logger inside lidar-ros: logs RF2O odom, SLAM map->base_link TF,
ESP32 /mecanum/sensors & /mecanum/status, and ros2 bag until SIGINT/SIGTERM."""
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
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class M01Recorder(Node):
    def __init__(self, out_dir: Path):
        super().__init__("m01_recorder")
        self.out_dir = out_dir
        self.t0 = time.monotonic()

        self.odom_f = (out_dir / "odom_rf2o.csv").open("w", newline="")
        self.odom_w = csv.writer(self.odom_f)
        self.odom_w.writerow(["wall_s", "elapsed_s", "stamp_s", "x", "y", "yaw", "vx", "vy", "wz"])

        self.tf_f = (out_dir / "pose_slam_tf.csv").open("w", newline="")
        self.tf_w = csv.writer(self.tf_f)
        self.tf_w.writerow(["wall_s", "elapsed_s", "map_x", "map_y", "map_yaw", "odom_x", "odom_y", "odom_yaw"])

        self.sens_f = (out_dir / "esp32_sensors.csv").open("w", newline="")
        self.sens_w = csv.writer(self.sens_f)
        self.sens_w.writerow(["wall_s", "elapsed_s", "topic", "line"])

        self.scan_meta = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Odometry, "/odom_lidar", self._on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(String, "/mecanum/sensors", lambda m: self._on_str("/mecanum/sensors", m), 50)
        self.create_subscription(String, "/mecanum/status", lambda m: self._on_str("/mecanum/status", m), 50)
        self.create_timer(0.1, self._on_tf_tick)

    def _on_scan(self, msg):
        if self.scan_meta is None:
            self.scan_meta = {
                "frame_id": msg.header.frame_id,
                "angle_min": msg.angle_min,
                "angle_max": msg.angle_max,
                "angle_increment": msg.angle_increment,
                "time_increment": msg.time_increment,
                "scan_time": msg.scan_time,
                "range_min": msg.range_min,
                "range_max": msg.range_max,
                "num_ranges": len(msg.ranges),
            }
            (self.out_dir / "lidar_scan_meta.json").write_text(json.dumps(self.scan_meta, indent=2) + "\n")

    def _on_odom(self, msg):
        now = time.monotonic()
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        tw = msg.twist.twist
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.odom_w.writerow([time.time(), now - self.t0, st, p.x, p.y, yaw, tw.linear.x, tw.linear.y, tw.angular.z])

    def _on_str(self, topic, msg):
        now = time.monotonic()
        self.sens_w.writerow([time.time(), now - self.t0, topic, msg.data])

    def _on_tf_tick(self):
        now = time.monotonic()
        try:
            tm = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.02))
            to = self.tf_buffer.lookup_transform("odom", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.02))
            self.tf_w.writerow([
                time.time(), now - self.t0,
                tm.transform.translation.x, tm.transform.translation.y, yaw_from_quat(tm.transform.rotation),
                to.transform.translation.x, to.transform.translation.y, yaw_from_quat(to.transform.rotation),
            ])
        except Exception:
            pass

    def close(self):
        for f in (self.odom_f, self.tf_f, self.sens_f):
            try:
                f.flush()
                f.close()
            except Exception:
                pass


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    bag_log = (out_dir / "bag_record.log").open("w")
    bag = subprocess.Popen(
        ["ros2", "bag", "record", "--storage", "sqlite3", "-o", str(out_dir / "bag"),
         "/odom_lidar", "/scan", "/tf", "/tf_static", "/map",
         "/mecanum/sensors", "/mecanum/status"],
        stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True,
    )
    stop_flag = [False]

    def handle(_sig, _frame):
        stop_flag[0] = True

    signal.signal(signal.SIGINT, handle)
    signal.signal(signal.SIGTERM, handle)

    rclpy.init()
    node = M01Recorder(out_dir)
    print(f"M01_RECORDER_STARTED {out_dir}", flush=True)
    try:
        while rclpy.ok() and not stop_flag[0]:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.close()
        try:
            os.killpg(os.getpgid(bag.pid), signal.SIGINT)
            bag.wait(timeout=8)
        except Exception:
            bag.kill()
        bag_log.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print("M01_RECORDER_STOPPED", flush=True)


if __name__ == "__main__":
    main()
