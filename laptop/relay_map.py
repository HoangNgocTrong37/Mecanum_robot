"""Relay Jetson ROS data and the customer's RViz route/initial-pose controls."""
import json
import math
import os
from pathlib import Path
import select
import shlex
import signal
import subprocess
import time
import uuid

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def set_xyz(point, values):
    point.x, point.y, point.z = map(float, values)


def set_rotation(rotation, values):
    rotation.x, rotation.y, rotation.z, rotation.w = map(float, values)


def stop_relay(_signum, _frame):
    raise KeyboardInterrupt


class Relay(Node):
    def __init__(self):
        super().__init__('jetson_map_relay')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grids = {topic: self.create_publisher(OccupancyGrid, topic, latched)
                      for topic in ('/map', '/global_costmap/costmap')}
        self.plan = self.create_publisher(NavPath, '/plan', latched)
        self.markers = self.create_publisher(MarkerArray, '/mecanum/waypoints', latched)
        self.ui = self.create_publisher(String, '/mecanum/ui_status', latched)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(PoseStamped, '/goal_pose', self.selected, 1)
        self.create_subscription(PointStamped, '/clicked_point', self.clicked, 1)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_pose, 1)
        self.create_subscription(String, '/mecanum/ui_command', self.control, 10)
        self.state = {'connected': False, 'localized': False, 'route_ready': False,
                      'count': 0, 'message': 'Đang kết nối Jetson.'}
        self.points = []
        self.multiple = True
        self.busy = False
        self.revision = None
        self.stream = None
        self.connected = False
        self.last_remote = -math.inf

    def status(self, message=None, **changes):
        self.state.update(changes)
        if message is not None:
            self.state['message'] = message
        self.ui.publish(String(data=json.dumps(self.state, ensure_ascii=False)))

    def send(self, command):
        if self.stream is None or not self.connected:
            self.status('Chưa nối được luồng ROS. Kiểm tra Jetson và LiDAR.', route_ready=False)
            return False
        try:
            self.stream.stdin.write((json.dumps(command) + '\n').encode())
            self.stream.stdin.flush()
            return True
        except (BrokenPipeError, OSError):
            self.status('Mất kết nối Jetson.', connected=False, route_ready=False)
            return False

    def publish_points(self):
        result = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        result.markers.append(clear)
        for index, (x, y, yaw) in enumerate(self.points):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id, marker.type = 'route_arrows', index, Marker.ARROW
            marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y = x, y
            marker.pose.orientation.z, marker.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            marker.scale.x, marker.scale.y, marker.scale.z = .22, .045, .06
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, .7, .1, 1.0
            result.markers.append(marker)
            label = Marker()
            label.header = marker.header
            label.ns, label.id, label.type = 'route_labels', index, Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, .15
            label.pose.orientation.w = 1.0
            label.scale.z = .13
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = str(index + 1)
            result.markers.append(label)
        self.markers.publish(result)
        self.status(count=len(self.points), route_ready=False)

    def request_route(self):
        self.publish_points()
        self.revision = uuid.uuid4().hex
        if self.points:
            self.send({'route': self.points, 'revision': self.revision})
        else:
            self.send({'clear': True})
            self.plan.publish(NavPath(header=self.header()))

    def header(self):
        message = PoseStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        return message.header

    def selected(self, msg):
        if self.busy:
            self.status('Dừng xe và tắt tay cầm trước khi chọn đích.')
            return
        if not self.connected:
            self.status('Chưa kết nối ROS trên Jetson; chưa nhận đích.')
            return
        p, q = msg.pose.position, msg.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in values) or norm < 1e-9:
            self.status('Chọn Fixed Frame là map và đặt hướng đích hợp lệ.')
            return
        x, y, z, w = (v/norm for v in (q.x, q.y, q.z, q.w))
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        if self.multiple and len(self.points) >= 50:
            self.status('Tối đa 50 điểm trong một tuyến.')
            return
        point = [p.x, p.y, yaw]
        self.points = self.points + [point] if self.multiple else [point]
        self.request_route()

    def clicked(self, msg):
        goal = PoseStamped()
        goal.header, goal.pose.position = msg.header, msg.point
        goal.pose.orientation.w = 1.0
        self.selected(goal)

    def initial_pose(self, msg):
        if self.busy or msg.header.frame_id != 'map':
            self.status('Dừng xe trước khi đặt vị trí ban đầu trong hệ map.')
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            self.status('Tư thế ban đầu không hợp lệ.')
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if self.send({'initial_pose': [p.x, p.y, yaw], 'covariance': list(msg.pose.covariance)}):
            self.points = []
            self.publish_points()

    def control(self, msg):
        try:
            command = json.loads(msg.data)
            if 'busy' in command:
                self.busy = bool(command['busy'])
                return
            if self.busy:
                self.status('Dừng xe trước khi sửa tuyến.')
                return
            if 'multiple' in command:
                self.multiple = bool(command['multiple'])
                self.points = []
            elif command.get('action') == 'undo':
                self.points = self.points[:-1]
            elif command.get('action') == 'clear':
                self.points = []
            else:
                return
            self.request_route()
        except (ValueError, KeyError, TypeError):
            self.status('Yêu cầu giao diện không hợp lệ.')

    def receive(self, data):
        self.last_remote = time.monotonic()
        if self.connected and self.state['message'] == 'Luồng ROS chậm hoặc mất kết nối.':
            self.status('Luồng ROS đã hồi phục. Chọn lại đích nếu chưa có đường.')
        if not self.connected:
            self.connected = True
            self.status('Đã kết nối ROS trên Jetson.', connected=True)
        if 'cells' in data:
            msg = OccupancyGrid()
            msg.header = self.header()
            msg.info.width, msg.info.height = data['width'], data['height']
            msg.info.resolution = data['resolution']
            set_xyz(msg.info.origin.position, data['origin'])
            set_rotation(msg.info.origin.orientation, data['rotation'])
            msg.data = data['cells']
            self.grids[data['topic']].publish(msg)
        if 'plan' in data:
            msg = NavPath(header=self.header())
            for item in data['plan']:
                point = PoseStamped(header=msg.header)
                set_xyz(point.pose.position, item['position'])
                set_rotation(point.pose.orientation, item['rotation'])
                msg.poses.append(point)
            self.plan.publish(msg)
        if 'localized' in data:
            self.status(localized=data['localized'])
        if 'position' in data:
            transform = TransformStamped()
            transform.header = self.header()
            transform.child_frame_id = 'base_link'
            set_xyz(transform.transform.translation, data['position'])
            set_rotation(transform.transform.rotation, data['rotation'])
            self.broadcaster.sendTransform(transform)
        if 'status' in data and data.get('revision') in (None, self.revision):
            self.status(data['status'], route_ready=data.get('route_ready', False))

    def command(self):
        source = (Path(__file__).resolve().parents[1] / 'jetson/navigation/stream_map.py').read_text()
        autostart = (
            'exec 8>"$HOME/lidar_test/.rviz-session.lock"; '
            'if flock -n 8; then '
            '  if ! docker exec lidar-ros pgrep -f "[a]sync_slam_toolbox_node|/[m]ap_server|[n]av2_plan.launch.py" >/dev/null 2>&1; then '
            '    docker exec -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros bash -c '
            '      "source /opt/ros/humble/setup.bash && source /results/rf2o_ws/install/setup.bash && '
            '       python3 -c \'import sys; sys.path.insert(0,\\"/results\\"); import mapping_session_worker as m; m.start_navigation()\'" >&2 || true; '
            '  fi; '
            '  exec 8>&-; '
            'fi && '
        )
        remote = ('python3 "$HOME/lidar_test/ensure_lidar_container.py" >&2 && '
                  'docker start lidar-ros >/dev/null && '
                  + autostart +
                  'docker exec -i -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros '
                  'bash -c \'source /opt/ros/humble/setup.bash && exec python3 -u -c "$1"\' stream '
                  + shlex.quote(source))
        return ['ssh', '-T', '-i', os.path.expanduser(os.environ.get(
            'JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
            '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', '-o', 'IPQoS=none',
            '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
            os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson'), remote]


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop_relay)
    signal.signal(signal.SIGTERM, stop_relay)
    node = Relay()
    retry_at = 0.0
    incoming = bytearray()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            if node.stream is None and time.monotonic() >= retry_at:
                node.stream = subprocess.Popen(node.command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE)
                node.connected = False
                node.points = []
                node.publish_points()
            stream = node.stream
            if stream is None:
                continue
            if select.select([stream.stdout], [], [], 0)[0]:
                data = os.read(stream.stdout.fileno(), 131072)
                if data:
                    incoming.extend(data)
                    while b'\n' in incoming:
                        line, _, rest = incoming.partition(b'\n')
                        incoming[:] = rest
                        node.receive(json.loads(line))
            if stream.poll() is not None:
                stream.stdin.close()
                stream.stdout.close()
                node.stream = None
                node.connected = False
                node.status('Chưa có luồng ROS. Kiểm tra kết nối Jetson và LiDAR.',
                            connected=False, localized=False, route_ready=False)
                retry_at = time.monotonic() + 5
                incoming.clear()
            elif node.connected and time.monotonic() - node.last_remote > 2:
                node.status('Luồng ROS chậm hoặc mất kết nối.', localized=False, route_ready=False)
    except KeyboardInterrupt:
        pass
    finally:
        if node.stream is not None:
            node.stream.stdin.close()
            try:
                node.stream.wait(timeout=3)
            except subprocess.TimeoutExpired:
                node.stream.terminate()
                node.stream.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
