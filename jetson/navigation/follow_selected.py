"""Navigate to the last previewed RViz goal while the operator holds L1."""
import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path
from tempfile import NamedTemporaryFile

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


def sample_pose(node, buffer):
    try:
        transform = buffer.lookup_transform('map', 'base_link', Time())
    except TransformException:
        return None
    age = (node.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds
    if abs(age) > 650_000_000:
        return None
    p, q = transform.transform.translation, transform.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return p.x, p.y, math.degrees(yaw)


def save_measurements(target, outcome, samples):
    directory = Path('/results/nav2_trials')
    directory.mkdir(exist_ok=True)
    prefix = datetime.now().strftime('%Y%m%d_%H%M%S_')
    with NamedTemporaryFile(mode='w', newline='', dir=directory, prefix=prefix,
                            suffix='.csv', delete=False) as output:
        writer = csv.writer(output)
        writer.writerow(['outcome', 'phase', 'goal_x_m', 'goal_y_m', 'goal_yaw_deg',
                         'x_m', 'y_m', 'yaw_deg', 'position_error_cm', 'heading_error_deg'])
        for phase, sample in samples.items():
            measurements = (None,) * 5
            if sample is not None:
                x, y, yaw = sample
                measurements = (*sample, 100 * math.hypot(x-target[0], y-target[1]),
                                math.remainder(yaw - math.degrees(target[2]), 360.0))
            writer.writerow((outcome, phase, *target[:2], math.degrees(target[2]), *measurements))
    return Path(output.name).name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--validate-route', action='store_true')
    parser.add_argument('--rviz-control', action='store_true')
    args = parser.parse_args()
    try:
        points = json.loads(Path('/results/selected_follow_path.json').read_text())
        if not isinstance(points, list) or not points or not all(
            isinstance(point, list) and len(point) in (2, 3) and all(
                type(value) in (int, float) and math.isfinite(value) for value in point
            ) for point in points
        ):
            raise ValueError('invalid path')
    except (OSError, ValueError):
        raise SystemExit('Chưa có đường hợp lệ. Hãy chọn lại đích trong RViz.')
    if args.validate_route:
        return 0
    target_x, target_y, *heading = points[-1]
    target_yaw = heading[0] if heading else 0.0
    target = target_x, target_y, target_yaw
    rclpy.init()
    node = rclpy.create_node('follow_selected_trial')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    navigator = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    last_enable = None
    velocity = None

    def on_enable(message):
        nonlocal last_enable
        last_enable = time.monotonic() if message.data else None

    def on_velocity(message):
        nonlocal velocity
        if any(abs(v) > 0.01 for v in (message.linear.x, message.linear.y, message.angular.z)):
            velocity = message

    def held():
        return last_enable is not None and time.monotonic() - last_enable < 0.30

    hold_sub = node.create_subscription(Bool, '/nav2_follow_enable', on_enable, 1)
    command_sub = node.create_subscription(Twist, '/nav2_follow_cmd', on_velocity, 1)
    active_pub = node.create_publisher(Bool, '/nav2_follow_trial_active', 1)
    handle = None
    samples = {}
    outcome = 'interrupted'
    try:
        if not navigator.wait_for_server(timeout_sec=10):
            raise RuntimeError('Navigator Nav2 chưa sẵn sàng.')
        deadline = time.monotonic() + 60
        if not args.check:
            print('Chờ tín hiệu Bắt đầu từ RViz.' if args.rviz_control else
                  'Chờ L1 tối đa 60 giây. Thả L1 để dừng và kết thúc lượt.', flush=True)
        while not (buffer.can_transform('map', 'base_link', Time()) and (args.check or held())):
            if time.monotonic() >= deadline:
                raise RuntimeError('Chưa nhận được vị trí xe hoặc L1.')
            rclpy.spin_once(node, timeout_sec=.05)
        position = buffer.lookup_transform('map', 'base_link', Time()).transform.translation
        if math.hypot(position.x-points[0][0], position.y-points[0][1]) > .20:
            raise RuntimeError('Xe cách đầu đường hơn 20 cm. Hãy lập lại đường từ vị trí hiện tại.')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target[:2]
        goal.pose.pose.orientation.z = math.sin(target_yaw / 2)
        goal.pose.pose.orientation.w = math.cos(target_yaw / 2)
        response = navigator.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, response, timeout_sec=3.0)
        if not response.done() or not response.result().accepted:
            raise RuntimeError('Nav2 không nhận đường đã chọn.')
        handle = response.result()
        if not args.check:
            samples['start'] = sample_pose(node, buffer)
        finish = handle.get_result_async()
        deadline = time.monotonic() + 4 if args.check else math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.04)
            if args.check and velocity is not None:
                print(f'PASS NavigateToPose output vx={velocity.linear.x:.3f}, wz={velocity.angular.z:.3f}', flush=True)
                return 0
            if not args.check and not held():
                raise RuntimeError('Đã dừng hoặc mất tín hiệu điều khiển.')
            if finish.done():
                if finish.result().status != GoalStatus.STATUS_SUCCEEDED:
                    outcome = 'nav2_failed'
                    raise RuntimeError('Nav2 dừng trước khi tới đích.')
                outcome = 'succeeded'
                print('Nav2 báo đã đến đích.', flush=True)
                return 0
            if not args.check:
                active_pub.publish(Bool(data=True))
        if args.check:
            raise RuntimeError('Không nhận được lệnh vận tốc trong lượt kiểm tra.')
        raise RuntimeError('ROS đã dừng.')
    except RuntimeError as error:
        print(error, flush=True)
        return 1
    finally:
        if rclpy.ok():
            active_pub.publish(Bool(data=False))
        if handle is not None and rclpy.ok():
            if not args.check:
                samples['at_stop'] = sample_pose(node, buffer)
                settle_until = time.monotonic() + 2.0
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=2)
            if not args.check and rclpy.ok():
                while rclpy.ok() and time.monotonic() < settle_until:
                    rclpy.spin_once(node, timeout_sec=.05)
                samples['after_2s'] = sample_pose(node, buffer)
                try:
                    filename = save_measurements(target, outcome, samples)
                    print(f'Đã lưu số đo vào ~/lidar_test/nav2_trials/{filename}', flush=True)
                except OSError as error:
                    print(f'Không lưu được số đo: {error}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
