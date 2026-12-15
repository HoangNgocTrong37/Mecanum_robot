#!/usr/bin/env python3
"""Scan gate node for TN4 (loss of /scan while RF2O TF on /scan_raw stays valid).
Relays /scan_raw -> /scan normally; pauses /scan when /exp/scan_gate = False."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class ScanGate(Node):
    def __init__(self):
        super().__init__("exp_scan_gate")
        self.enabled = True
        self.pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan_raw", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, "/exp/scan_gate", self._on_gate, 10)

    def _on_scan(self, msg):
        if self.enabled:
            self.pub.publish(msg)

    def _on_gate(self, msg):
        self.enabled = bool(msg.data)
        self.get_logger().info(f"scan_gate -> {self.enabled}")


def main():
    rclpy.init()
    node = ScanGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
