"""Read map updates and the robot pose inside the Jetson's ROS container."""
import json
import math
import os
import select
import sys
import time
from contextlib import suppress
from pathlib import Path as FilePath
from tempfile import NamedTemporaryFile

import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def xyz(point):
    return [point.x, point.y, point.z]


def quaternion(rotation):
    return [rotation.x, rotation.y, rotation.z, rotation.w]


def send_map(msg, topic='/map'):
    info = msg.info
    print(json.dumps({
        'topic': topic, 'width': info.width, 'height': info.height, 'resolution': info.resolution,
        'origin': xyz(info.origin.position), 'rotation': quaternion(info.origin.orientation),
        'cells': list(msg.data),
    }), flush=True)


def send_plan(msg):
    poses = [{'position': xyz(pose.pose.position), 'rotation': quaternion(pose.pose.orientation)}
             for pose in msg.poses]
    print(json.dumps({'plan': poses}), flush=True)


last_costmap = -math.inf


def preview_costmap(msg):
    global last_costmap
    now = time.monotonic()
    if now - last_costmap >= 0.9:
        last_costmap = now
        send_map(msg, '/global_costmap/costmap')


rclpy.init()
node = Node('ssh_map_stream')
planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
buffer = Buffer()
listener = TransformListener(buffer, node)
map_sub = node.create_subscription(
    OccupancyGrid, '/map', send_map,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)
plan_sub = node.create_subscription(Path, '/plan', send_plan, 10)
costmap_sub = node.create_subscription(
    OccupancyGrid, '/global_costmap/costmap',
    preview_costmap,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)


selected_path = FilePath('/results/selected_follow_path.json')
request_pending = False
incoming = bytearray()
running = True


def report_plan_error(message):
    print(json.dumps({'plan': []}), flush=True)
    print(json.dumps({'status': message}), flush=True)


def plan_completed(future, goal_yaw):
    global request_pending
    request_pending = False
    result = future.result()
    if result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
        points = []
        for pose in result.result.path.poses:
            x, y, _ = xyz(pose.pose.position)
            q = pose.pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            points.append([x, y, yaw])
        points[-1][2] = goal_yaw
        temporary = None
        try:
            with NamedTemporaryFile(mode='w', dir=selected_path.parent, delete=False) as output:
                temporary = FilePath(output.name)
                json.dump(points, output)
            temporary.replace(selected_path)
        except OSError as error:
            report_plan_error(f'Không lưu được đường: {error}')
            return
        finally:
            if temporary is not None:
                with suppress(OSError):
                    temporary.unlink(missing_ok=True)
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
        distance = f'{length:.2f}'.replace('.', ',')
        print(json.dumps({'status': f'Đã lập và lưu đường: {distance} m, {len(points)} điểm.'}), flush=True)
    else:
        report_plan_error('Nav2 không tìm được đường đến điểm đã chọn.')


def goal_received(future, goal_yaw):
    global request_pending
    goal = future.result()
    if goal.accepted:
        goal.get_result_async().add_done_callback(lambda result: plan_completed(result, goal_yaw))
    else:
        request_pending = False
        report_plan_error('Nav2 từ chối điểm đã chọn.')


def request_plan(x, y, yaw=0.0):
    global request_pending
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        report_plan_error('Vị trí hoặc hướng đích không hợp lệ.')
        return
    if request_pending:
        print(json.dumps({'status': 'Đang lập đường. Hãy đợi rồi chọn lại.'}), flush=True)
        return
    try:
        selected_path.unlink(missing_ok=True)
    except OSError as error:
        report_plan_error(f'Không xóa được đường đã chọn trước đó: {error}')
        return
    if not planner.server_is_ready():
        report_plan_error('Planner Nav2 chưa sẵn sàng.')
        return
    request = ComputePathToPose.Goal()
    request.goal.header.frame_id = 'map'
    request.goal.header.stamp = node.get_clock().now().to_msg()
    request.goal.pose.position.x = x
    request.goal.pose.position.y = y
    request.goal.pose.orientation.z = math.sin(yaw / 2)
    request.goal.pose.orientation.w = math.cos(yaw / 2)
    request.planner_id = 'GridBased'
    request_pending = True
    planner.send_goal_async(request).add_done_callback(lambda goal: goal_received(goal, yaw))


def handle_input():
    if not select.select([sys.stdin], [], [], 0)[0]:
        return True
    data = os.read(sys.stdin.fileno(), 4096)
    if not data:
        return False
    incoming.extend(data)
    while b'\n' in incoming:
        line, _, rest = incoming.partition(b'\n')
        incoming[:] = rest
        try:
            command = json.loads(line)
            request_plan(*map(float, command['goal']))
        except (KeyError, TypeError, ValueError):
            print(json.dumps({'status': 'Vị trí hoặc hướng đích không hợp lệ.'}), flush=True)
    if len(incoming) > 4096:
        incoming.clear()
    return True


def send_pose():
    global running
    if not handle_input():
        running = False
        return
    if buffer.can_transform('map', 'base_link', Time()):
        pose = buffer.lookup_transform('map', 'base_link', Time()).transform
        print(json.dumps({'position': xyz(pose.translation), 'rotation': quaternion(pose.rotation)}), flush=True)
    else:
        print('{}', flush=True)


timer = node.create_timer(0.2, send_pose)
try:
    while running and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.25)
except (KeyboardInterrupt, BrokenPipeError, ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
