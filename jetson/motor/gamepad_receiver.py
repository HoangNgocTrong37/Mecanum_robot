"""Receive gamepad samples requested by the Jetson and reuse the motor bridge."""
import argparse
import json
import math
import os
import select
import secrets
import socket
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, UInt8

from keyboard_drive import (
    FORWARD_REQUEST, LATERAL_REQUEST, MANUAL_LATERAL_SIGN, MANUAL_ROTATION_SIGN,
    PWM_LIMIT, ROTATION_REQUEST,
)
from mecanum_bridge import MecanumBridge
from control_core import TWIST_V3_MANUAL


FOLLOW_MAX_YAW_RATE = 0.50


def manual_request(values, twist_mode=False):
    mx, my, mz = TWIST_V3_MANUAL if twist_mode else (FORWARD_REQUEST, LATERAL_REQUEST, ROTATION_REQUEST)
    request = Twist()
    request.linear.x = values[0] * mx
    request.linear.y = values[1] * MANUAL_LATERAL_SIGN * my
    request.angular.z = values[2] * MANUAL_ROTATION_SIGN * mz
    return request


def datagram_gamepad(bridge):
    """Use short-lived UDP challenges so delayed packets cannot renew motion."""
    secret = secrets.token_hex(24)
    pending = {}
    client = None
    sequence = 0
    next_poll = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as channel:
        channel.bind(('0.0.0.0', 0))
        print(f'UDP_READY {channel.getsockname()[1]} {secret}', flush=True)
        while rclpy.ok() and not bridge.fault:
            rclpy.spin_once(bridge, timeout_sec=0)
            now = time.monotonic()
            if client is not None and now >= next_poll:
                sequence += 1
                pending = {seq: stamp for seq, stamp in pending.items() if now-stamp < .25}
                pending[sequence] = now
                channel.sendto(f'POLL {sequence}'.encode(), client)
                next_poll = now + .05
            readable, _, _ = select.select([0, channel], [], [], .005)
            if 0 in readable:
                # The SSH session owns the receiver lifetime.
                if not os.read(0, 256):
                    return 0
            if channel not in readable:
                continue
            packet, address = channel.recvfrom(1024)
            fields = packet.decode('ascii', errors='replace').split()
            if not fields or not secrets.compare_digest(fields[0], secret):
                continue
            if client is None and fields == [secret, 'HELLO']:
                client = address
                continue
            if address != client or len(fields) != 6 or fields[2] not in ('0', '1'):
                continue
            try:
                seq = int(fields[1])
                values = tuple(map(float, fields[3:]))
            except ValueError:
                continue
            stamp = pending.pop(seq, None)
            if (stamp is None or time.monotonic()-stamp >= .25 or
                    not all(math.isfinite(v) and abs(v) <= 1 for v in values)):
                continue
            pending = {s: t for s, t in pending.items() if s > seq}
            bridge.on_cmd(manual_request(values, bridge.twist_mode) if fields[2] == '1' else Twist())
    return 1


def datagram_follow(bridge, follow):
    """Non-blocking 20 Hz UDP heartbeat for autonomous --follow / --detour runs.

    Avoids TCP SSH head-of-line blocking (RTO 500-1700 ms) over Wi-Fi while
    preserving immediate stop on explicit enabled=0 or SSH EOF, plus an 0.80 s
    watchdog on true connection loss. All LiDAR/odom safety stays local on Jetson.
    """
    secret = secrets.token_hex(24)
    pending = {}
    client = None
    sequence = 0
    last_enable_ok = -math.inf
    last_poll_age = 0.0
    next_tick = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as channel:
        channel.bind(('0.0.0.0', 0))
        print(f'UDP_READY {channel.getsockname()[1]} {secret}', flush=True)
        while rclpy.ok() and not bridge.fault:
            rclpy.spin_once(bridge, timeout_sec=0)
            now = time.monotonic()
            readable, _, _ = select.select([0, channel], [], [], .008)
            if 0 in readable:
                # The SSH session owns the receiver lifetime; EOF or STOP halts immediately.
                data = os.read(0, 256)
                if not data or b'STOP' in data:
                    return 0
            if channel in readable:
                packet, address = channel.recvfrom(1024)
                fields = packet.decode('ascii', errors='replace').split()
                if fields and secrets.compare_digest(fields[0], secret):
                    if client is None and fields == [secret, 'HELLO']:
                        client = address
                    elif address == client and len(fields) >= 3 and fields[2] in ('0', '1'):
                        try:
                            seq = int(fields[1])
                        except ValueError:
                            seq = -1
                        if fields[2] == '0':
                            # Explicit operator STOP always takes effect immediately.
                            last_enable_ok = -math.inf
                            pending.clear()
                        else:
                            stamp = pending.pop(seq, None)
                            if stamp is not None and now - stamp < 2.2:
                                last_enable_ok = now
                                last_poll_age = now - stamp
                                pending = {s: t for s, t in pending.items() if s > seq}
            now = time.monotonic()
            if now >= next_tick:
                if client is not None:
                    sequence += 1
                    pending = {seq: stamp for seq, stamp in pending.items() if now - stamp < 2.5}
                    pending[sequence] = now
                    try:
                        channel.sendto(f'POLL {sequence}'.encode(), client)
                    except OSError:
                        pass
                held = (now - last_enable_ok) < 2.0
                poll_age = last_poll_age if held else (now - last_enable_ok if math.isfinite(last_enable_ok) else 0.0)
                msg = follow.motor_request(held, poll_age=poll_age)
                bridge.on_cmd(msg)
                next_tick = now + 0.05
    return 1


class FollowGate:
    def __init__(self, bridge, detour=False):
        self.bridge = bridge
        self.detour = detour
        self.command_stamp = -math.inf
        self.command = None
        self.command_time = self.scan_time = self.odom_time = self.active_time = -math.inf
        self.scan_valid = self.near_body = self.ahead_blocked = False
        self.rear_blocked = self.left_blocked = self.right_blocked = False
        self.sensor_block = None
        self.diagnostic_at = -math.inf
        if detour:
            self.interlock_pub = bridge.create_publisher(UInt8, '/nav2_route_interlock', 1)
            bridge.create_subscription(TwistStamped, '/nav2_route_cmd', self.receive_route, 1)
        else:
            self.enable_pub = bridge.create_publisher(Bool, '/nav2_follow_enable', 1)
            bridge.create_subscription(Twist, '/nav2_follow_cmd', self.receive_command, 1)
            bridge.create_subscription(Bool, '/nav2_follow_trial_active', self.receive_trial, 1)
        bridge.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        bridge.create_subscription(Odometry, '/odom_lidar', self.receive_odom, qos_profile_sensor_data)

    def receive_route(self, message):
        self.command_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if message.header.frame_id == 'base_link' and self.fresh_route():
            self.receive_command(message.twist)
        else:
            self.command = None

    def fresh_route(self):
        age = self.bridge.get_clock().now().nanoseconds * 1e-9 - self.command_stamp
        return -0.05 <= age < 0.20

    def receive_command(self, message):
        self.command = message
        self.command_time = time.monotonic()

    def receive_odom(self, _message):
        self.odom_time = time.monotonic()

    def receive_trial(self, message):
        self.active_time = time.monotonic() if message.data else -math.inf

    def receive_scan(self, message):
        self.scan_time = time.monotonic()
        hits = 0
        self.near_body = self.ahead_blocked = False
        self.rear_blocked = self.left_blocked = self.right_blocked = False
        for index, distance in enumerate(message.ranges):
            if not (math.isfinite(distance) and message.range_min <= distance <= message.range_max):
                continue
            hits += 1
            angle = message.angle_min + index * message.angle_increment
            # Measured laser mount: x=0.06 m and yaw=pi in base_link.
            x = 0.06 - distance * math.cos(angle)
            y = -distance * math.sin(angle)
            if abs(x) <= 0.15 and abs(y) <= 0.17:
                continue
            self.near_body |= math.hypot(x, y) < 0.27
            self.ahead_blocked |= 0.15 < x < 0.37 and abs(y) < 0.23
            self.rear_blocked |= -0.37 < x < -0.15 and abs(y) < 0.23
            self.left_blocked |= abs(x) < 0.21 and 0.17 < y < 0.37
            self.right_blocked |= abs(x) < 0.21 and -0.37 < y < -0.17
        self.scan_valid = hits >= 30

    def motor_request(self, held, poll_age=0.0):
        now = time.monotonic()
        block = None
        if held:
            if not self.scan_valid or now - self.scan_time >= 0.35:
                block = 'Chưa có dữ liệu LiDAR đủ mới để chạy theo tuyến.'
            elif now - self.odom_time >= 0.35:
                block = 'Dữ liệu odometry LiDAR đến muộn, đã dừng.'
        if block is not None and block != self.sensor_block:
            print(block, flush=True)
        self.sensor_block = block
        ready = held and block is None
        active = now - self.active_time < 0.25
        command_timeout = 0.25
        if self.detour:
            sensors_fresh = self.scan_valid and now - min(self.scan_time, self.odom_time) < 0.35
            near_clear = sensors_fresh and not (self.near_body or self.ahead_blocked)
            self.interlock_pub.publish(UInt8(data=int(held) | (int(near_clear) << 1)))
            ready = held and near_clear
            active = self.fresh_route()
            command_timeout = 0.20
            if not ready:
                self.command = None
        else:
            self.enable_pub.publish(Bool(data=ready))
        result = Twist()
        if (ready and not self.near_body and active and self.command is not None
                and now - self.command_time < command_timeout):
            vx = self.command.linear.x
            vy = self.command.linear.y
            wz = self.command.angular.z
            if all(math.isfinite(v) for v in (vx, vy, wz)):
                if self.bridge.twist_mode:
                    # V3 holonomic mecanum mode: allow (vx, vy, wz) with 4-direction obstacle guards.
                    maximum = 0.16
                    safe_vx = 0.0 if (vx > 0 and self.ahead_blocked) or (vx < 0 and self.rear_blocked) else vx
                    safe_vy = 0.0 if (vy > 0 and self.left_blocked) or (vy < 0 and self.right_blocked) else vy
                    speed = math.hypot(safe_vx, safe_vy)
                    if speed > maximum and speed > 1e-6:
                        scale = maximum / speed
                        safe_vx *= scale
                        safe_vy *= scale
                    result.linear.x = safe_vx
                    result.linear.y = MANUAL_LATERAL_SIGN * safe_vy
                    limited_yaw = max(-FOLLOW_MAX_YAW_RATE, min(wz, FOLLOW_MAX_YAW_RATE))
                    result.angular.z = MANUAL_ROTATION_SIGN * limited_yaw
                elif not (vx > 0 and self.ahead_blocked):
                    # Legacy V2 open-loop PWM conversion.
                    result.linear.x = min(max(vx, 0.0), 0.10) * 3.54
                    limited_yaw = max(-FOLLOW_MAX_YAW_RATE, min(wz, FOLLOW_MAX_YAW_RATE))
                    result.angular.z = MANUAL_ROTATION_SIGN * limited_yaw * 4.29
        if now - self.diagnostic_at >= 1.0:
            self.diagnostic_at = now
            reason = ('poll_or_operator' if not held else 'scan' if not self.scan_valid or now-self.scan_time >= .35
                      else 'odom' if now-self.odom_time >= .35 else 'near_body' if self.near_body
                      else 'ahead' if self.ahead_blocked and self.command is not None and self.command.linear.x > 0
                      else 'inactive' if not active else 'command' if now-self.command_time >= command_timeout
                      else 'ready')
            print('GATE ' + json.dumps({'reason': reason, 'poll_ms': round(1000*poll_age, 1),
                'scan_ms': round(min(999999, 1000*(now-self.scan_time)), 1),
                'odom_ms': round(min(999999, 1000*(now-self.odom_time)), 1),
                'pwm': list(self.bridge.applied_pwm), 'peak_pwm': self.bridge.peak_pwm}), flush=True)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--drive', action='store_true')
    mode.add_argument('--follow', action='store_true')
    mode.add_argument('--detour', action='store_true')
    parser.add_argument('--udp', action='store_true')
    args = parser.parse_args()
    follow_mode = args.follow or args.detour
    rclpy.init(args=[
        '--ros-args', '-p', f'enable_motion:={str(args.drive or follow_mode).lower()}',
        '-p', 'port:=/dev/ttyUSB0', '-p', 'wheel_radius:=0.047',
        '-p', 'lx:=0.092', '-p', 'ly:=0.1375', '-p', 'pwm_per_rad_s:=9.55',
        '-p', f'pwm_limit:={80 if follow_mode else PWM_LIMIT}', '-p', f'max_vx:={FORWARD_REQUEST}',
        '-p', f'max_vy:={LATERAL_REQUEST}', '-p', f'max_wz:={ROTATION_REQUEST}',
        '-p', 'cmd_timeout:=0.3',
    ])
    bridge = None
    try:
        bridge = MecanumBridge()
        bridge.destroy_subscription(bridge.sub)
        follow = FollowGate(bridge, args.detour) if follow_mode else None
        print('ESP32: bắt tay thành công.', flush=True)
        if args.udp:
            if follow is not None:
                return datagram_follow(bridge, follow)
            return datagram_gamepad(bridge)
        for token in range(1, 2**63):
            if not rclpy.ok() or bridge.fault:
                return 1
            started = time.monotonic()
            print(f'POLL {token}', flush=True)
            reply = bytearray()
            while b'\n' not in reply:
                rclpy.spin_once(bridge, timeout_sec=0)
                if not rclpy.ok() or bridge.fault:
                    return 1
                if select.select([0], [], [], 0.015)[0]:
                    chunk = os.read(0, 256)
                    if not chunk:
                        return 0
                    reply.extend(chunk)
                    if len(reply) > 256:
                        raise RuntimeError('Gói tay cầm quá dài')
            fields = reply.decode('ascii').split()
            if len(fields) != 5 or fields[0] != str(token) or fields[1] not in ('0', '1'):
                raise RuntimeError('Gói tay cầm không hợp lệ')
            values = tuple(map(float, fields[2:]))
            if not all(math.isfinite(v) and abs(v) <= 1 for v in values):
                raise RuntimeError('Giá trị cần analog không hợp lệ')
            # Late replies cannot renew the motion watchdog. Continue polling
            # after consuming them so a short Wi-Fi delay can recover.
            fresh_reply = time.monotonic() - started < 0.25
            msg = Twist()
            if follow is not None:
                msg = follow.motor_request(fields[1] == '1' and fresh_reply,
                                           poll_age=time.monotonic() - started)
            elif fields[1] == '1' and fresh_reply:
                msg = manual_request(values, bridge.twist_mode)
            bridge.on_cmd(msg)
            while rclpy.ok() and not bridge.fault and time.monotonic() < started + 0.05:
                rclpy.spin_once(bridge, timeout_sec=0.01)
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print(f'Dừng tay cầm: {error}', flush=True)
        return 1
    finally:
        if bridge is not None:
            try:
                bridge.stop_and_close()
            finally:
                bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
