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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_srvs.srv import Empty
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


sys.path.insert(0, "/results")
from route_selection import save_route, validate_waypoints

rclpy.init()
node = Node('ssh_map_stream')
planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
buffer = Buffer()
listener = TransformListener(buffer, node)
map_sub = node.create_subscription(
    OccupancyGrid, '/map', send_map,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)
plan_sub = node.create_subscription(Path, '/plan', lambda msg: send_plan(msg) if busy() else None, 10)
costmap_sub = node.create_subscription(
    OccupancyGrid, '/global_costmap/costmap',
    preview_costmap,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)


selected_path = FilePath('/results/selected_route.json')
selected_path.unlink(missing_ok=True)
FilePath('/results/selected_follow_path.json').unlink(missing_ok=True)
revision = None
active_at = -math.inf
incoming = bytearray()
running = True
initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
clear_global_cli = node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
clear_local_cli = node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
nomotion_cli = node.create_client(Empty, '/request_nomotion_update')
clear_costmap_at = None


def on_active(message):
    global active_at
    active_at = time.monotonic() if message.data else -math.inf


def busy():
    return time.monotonic() - active_at < 1.0


active_sub = node.create_subscription(Bool, '/nav2_follow_trial_active', on_active, 1)


def status(message, ready=False, token=None):
    print(json.dumps({'status': message, 'route_ready': ready, 'revision': token}), flush=True)


def clear_selection():
    global revision
    revision = None
    selected_path.unlink(missing_ok=True)
    FilePath('/results/selected_follow_path.json').unlink(missing_ok=True)
    print(json.dumps({'plan': []}), flush=True)


def make_pose(point):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = point[:2]
    pose.pose.orientation.z = math.sin(point[2] / 2)
    pose.pose.orientation.w = math.cos(point[2] / 2)
    return pose


def request_route(command):
    global revision
    if busy():
        status('Dừng xe trước khi thay đổi tuyến.')
        return
    clear_selection()
    token = str(command['revision'])
    points = validate_waypoints(command['route'])
    revision = token
    if not planner.server_is_ready():
        status('Planner chưa sẵn sàng. Nạp bản đồ và đặt vị trí xe.', token=token)
        return
    status('Đang lập đường qua {} điểm.'.format(len(points)), token=token)

    def plan_leg(index, accumulated):
        if revision != token:
            return
        request = ComputePathToPose.Goal()
        request.goal = make_pose(points[index])
        request.planner_id = 'GridBased'
        if index:
            request.use_start = True
            request.start = make_pose(points[index - 1])

        def completed(future):
            if revision != token:
                return
            response = future.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.path.poses:
                status('Không tìm được đường tới điểm {}.'.format(index + 1), token=token)
                return
            leg = []
            for pose in response.result.path.poses:
                p, q = pose.pose.position, pose.pose.orientation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                leg.append([p.x, p.y, yaw])
            leg[-1][2] = points[index][2]
            merged = accumulated + leg
            if index + 1 < len(points):
                plan_leg(index + 1, merged)
                return
            try:
                save_route(selected_path, token, points, merged)
                with NamedTemporaryFile(mode='w', dir=selected_path.parent, delete=False) as output:
                    temporary = FilePath(output.name)
                    json.dump(merged, output)
                temporary.replace(FilePath('/results/selected_follow_path.json'))
            except (OSError, ValueError) as error:
                status('Không lưu được tuyến: {}'.format(error), token=token)
                return
            path = Path()
            for x, y, yaw in merged:
                path.poses.append(make_pose([x, y, yaw]))
            send_plan(path)
            length = sum(math.hypot(a[0]-b[0], a[1]-b[1]) for a,b in zip(merged, merged[1:]))
            status('Đã lập tuyến {} điểm, {} m.'.format(len(points),
                   '{:.2f}'.format(length).replace('.', ',')), True, token)

        def accepted(future):
            handle = future.result()
            if revision != token:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                status('Nav2 từ chối điểm {}.'.format(index + 1), token=token)
                return
            handle.get_result_async().add_done_callback(completed)

        planner.send_goal_async(request).add_done_callback(accepted)

    plan_leg(0, [])


def handle_input():
    global clear_costmap_at
    if clear_costmap_at is not None and time.monotonic() >= clear_costmap_at:
        clear_costmap_at = None
        if nomotion_cli.service_is_ready():
            nomotion_cli.call_async(Empty.Request())
        if clear_global_cli.service_is_ready():
            clear_global_cli.call_async(ClearEntireCostmap.Request())
        if clear_local_cli.service_is_ready():
            clear_local_cli.call_async(ClearEntireCostmap.Request())
    if not select.select([sys.stdin], [], [], 0)[0]:
        return True
    data = os.read(sys.stdin.fileno(), 16384)
    if not data:
        return False
    incoming.extend(data)
    if len(incoming) > 65536:
        raise RuntimeError('Yêu cầu giao diện quá dài.')
    while b'\n' in incoming:
        line, _, rest = incoming.partition(b'\n')
        incoming[:] = rest
        try:
            command = json.loads(line)
            if 'route' in command:
                request_route(command)
            elif 'clear' in command and not busy():
                clear_selection()
                status('Đã xóa tuyến.')
            elif 'initial_pose' in command and not busy():
                point = validate_waypoints([command['initial_pose']])[0]
                covariance = command['covariance']
                if len(covariance) != 36 or not all(math.isfinite(v) for v in covariance):
                    raise ValueError('Độ bất định tư thế không hợp lệ.')
                clear_selection()
                msg = PoseWithCovarianceStamped()
                pose = make_pose(point)
                msg.header, msg.pose.pose = pose.header, pose.pose
                msg.pose.covariance = list(map(float, covariance))
                initial_pub.publish(msg)
                clear_costmap_at = time.monotonic() + 0.35
                status('Đã gửi vị trí & hướng tới AMCL; đang làm sạch lớp vật cản cũ.')
        except (KeyError, TypeError, ValueError) as error:
            status('Yêu cầu không hợp lệ: {}'.format(error))
    return True


def send_pose():
    global running
    if not handle_input():
        running = False
        return
    try:
        transform = buffer.lookup_transform('map', 'base_link', Time())
        age = abs(node.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds)
        if age < 700000000:
            pose = transform.transform
            print(json.dumps({'position': xyz(pose.translation),
                              'rotation': quaternion(pose.rotation), 'localized': True}), flush=True)
        else:
            print(json.dumps({'localized': False}), flush=True)
    except Exception:
        print(json.dumps({'localized': False}), flush=True)


timer = node.create_timer(0.2, send_pose)
try:
    while running and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.25)
except (KeyboardInterrupt, BrokenPipeError, ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
