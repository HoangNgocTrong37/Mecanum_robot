"""Run one selected route, detouring on the live costmap before rejoining it."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8
from tf2_ros import Buffer, TransformException, TransformListener

from route_geometry import Grid, Pose, Route, blocked_interval, candidates, segment_clear

from route_execution import (ENTRY_STEP, ENTRY_XY, LOOK_AHEAD, MAX_CANDIDATES, MAX_SEARCH,
                             RADIUS, STEP, StopTrial, run_trial)

SCAN_AGE, ODOM_AGE, TF_AGE, GRID_AGE = 0.35, 0.35, 0.5, 0.65
HELD, NEAR_CLEAR = 1, 2


def yaw(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('Quaternion không hợp lệ')
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def pose_from_msg(msg):
    return Pose(msg.position.x, msg.position.y, yaw(msg.orientation))


def load_route(filename):
    points = json.loads(Path(filename).read_text())
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError('Chế độ đi vòng cần tuyến có đoạn di chuyển.')
    if any(not isinstance(p, list) or len(p) not in (2, 3) for p in points):
        raise ValueError('Dùng các điểm [x, y] hoặc [x, y, yaw].')
    poses = [Pose(*map(float, p)) for p in points]
    if any(not all(map(math.isfinite, (p.x, p.y, p.yaw))) for p in poses):
        raise ValueError('Tọa độ tuyến không hợp lệ.')
    route = Route(poses)
    if not math.isfinite(route.length) or route.length <= 0:
        raise ValueError('Chế độ đi vòng cần tuyến có đoạn di chuyển hợp lệ.')
    return route


class Supervisor(Node):
    def __init__(self, route):
        super().__init__('route_supervisor')
        self.route = route
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.controller = ActionClient(self, FollowPath, '/follow_path')
        self.output = self.create_publisher(TwistStamped, '/nav2_route_cmd', 1)
        self.active_path = self.create_publisher(PathMsg, '/route_supervisor/active_path', 1)
        self.grid = self.odom = self.scan = self.interlock = self.raw = None
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_lidar', self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(UInt8, '/nav2_route_interlock', self.receive_interlock, 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.receive_grid, qos)

    def state(self, name, detail=''):
        self.get_logger().info(f'{name} {detail}')

    def receive_scan(self, msg):
        self.scan = (msg.header.stamp, time.monotonic())

    def receive_odom(self, msg):
        self.odom = (msg, time.monotonic())

    def receive_interlock(self, msg):
        self.interlock = (msg.data, time.monotonic())

    def receive_grid(self, msg):
        self.grid = None
        m = msg.info
        if (msg.header.frame_id == 'map' and m.width and m.height
                and math.isfinite(m.resolution) and m.resolution > 0
                and len(msg.data) == m.width * m.height):
            try:
                origin = pose_from_msg(m.origin)
            except ValueError:
                return
            if all(map(math.isfinite, (origin.x, origin.y, origin.yaw))):
                self.grid = (Grid(m.width, m.height, m.resolution, origin, msg.data),
                             msg.header.stamp, time.monotonic())

    def send(self, twist=None):
        out = TwistStamped()
        out.header.frame_id = 'base_link'
        out.header.stamp = self.get_clock().now().to_msg()
        if twist is not None:
            out.twist = twist
        self.output.publish(out)

    def closed(self):
        self.raw = None
        self.send()

    def bits(self):
        if self.interlock and time.monotonic() - self.interlock[1] < 0.25:
            return self.interlock[0]
        return 0

    def near_clear(self):
        return bool(self.bits() & NEAR_CLEAR)

    def require_held(self):
        if not self.bits() & HELD:
            raise StopTrial('Thả L1 hoặc mất heartbeat tay cầm.')

    def fresh(self, stamp, age, future=0.05):
        t = stamp.sec + stamp.nanosec * 1e-9
        return t > 0 and -future <= self.get_clock().now().nanoseconds * 1e-9 - t <= age

    def snapshot(self):
        now = time.monotonic()
        if not (self.scan and now - self.scan[1] <= SCAN_AGE and self.fresh(self.scan[0], SCAN_AGE)
                and self.odom and now - self.odom[1] <= ODOM_AGE
                and self.fresh(self.odom[0].header.stamp, ODOM_AGE)
                and self.grid and now - self.grid[2] <= GRID_AGE
                and self.fresh(self.grid[1], GRID_AGE)):
            return None
        try:
            local = self.buffer.lookup_transform('odom', 'base_link', Time())
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
            if not self.fresh(local.header.stamp, TF_AGE) or not self.fresh(tf.header.stamp, TF_AGE, .50):
                return None
            p, a = tf.transform.translation, yaw(tf.transform.rotation)
            twist = self.odom[0].twist.twist
            speed = math.hypot(twist.linear.x, twist.linear.y)
            if not all(map(math.isfinite, (p.x, p.y, a, speed, twist.angular.z))):
                return None
        except (TransformException, ValueError):
            return None
        return Pose(p.x, p.y, a), self.grid[0], speed, abs(twist.angular.z)

    def spin(self):
        rclpy.spin_once(self, timeout_sec=0.025)

    def until(self, future, deadline):
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            self.spin()
        return future.done()

    def wait_stopped(self, timeout=4.0):
        self.state('HOLD_STOP')
        stopped_since = None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin()
            self.require_held()
            self.closed()
            data = self.snapshot()
            now = time.monotonic()
            if data and data[2] <= 0.02 and data[3] <= 0.06:
                stopped_since = now if stopped_since is None else stopped_since
                if now - stopped_since >= 0.40:
                    return data
            else:
                stopped_since = None
        raise StopTrial('Không xác nhận được dữ liệu hợp lệ và xe đứng yên.')

    def pose_msg(self, p):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = p.x, p.y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(p.yaw / 2), math.cos(p.yaw / 2)
        return msg

    def request(self, client, goal, deadline):
        self.closed()
        if not client.server_is_ready():
            raise StopTrial('Action server không sẵn sàng.')
        response = client.send_goal_async(goal)
        # Never launch a second action after an uncertain acceptance.
        if not self.until(response, deadline):
            self.until(response, time.monotonic() + 2.0)
            if response.done() and response.result().accepted:
                handle = response.result()
                self.drain(handle, handle.get_result_async())
            raise StopTrial('Không xác nhận được action; kiểm tra/hủy goal cũ trước lượt mới.')
        handle = response.result()
        return (handle, handle.get_result_async()) if handle.accepted else (None, None)

    def drain(self, handle, result):
        self.closed()
        if handle is not None and not result.done():
            handle.cancel_goal_async()
            if not self.until(result, time.monotonic() + 2.0):
                raise StopTrial('Goal cũ chưa thực sự kết thúc. Khởi động lại action server trước lượt tiếp theo.')

    def track(self, route, state, progress=None):
        self.state(state)
        self.require_held()
        if not self.bits() & NEAR_CLEAR:
            return 'NEAR_STOP'
        goal = FollowPath.Goal()
        goal.controller_id, goal.goal_checker_id = 'FollowPath', 'goal_checker'
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.get_clock().now().to_msg()
        goal.path.poses = [self.pose_msg(pose) for pose in route.poses]
        self.active_path.publish(goal.path)
        handle, result = self.request(self.controller, goal, time.monotonic() + 2.0)
        if handle is None:
            raise StopTrial('Controller từ chối đường.')
        station = 0.0
        sub = None
        try:
            # A new volatile reader per accepted goal, only after draining the
            # previous action. The controller must have no other action client.
            sub = self.create_subscription(Twist, '/nav2_follow_cmd',
                                           lambda msg: setattr(self, 'raw', msg), 1)
            while rclpy.ok():
                self.spin()
                self.require_held()
                data = self.snapshot()
                if data is None:
                    return 'STALE'
                pose, grid = data[:2]
                station = route.advance(station, pose, 0.12)
                if progress is not None:
                    progress(station)
                if (not segment_clear(grid, pose, route.at(station), RADIUS, STEP)
                        or blocked_interval(route, grid, station, station + LOOK_AHEAD, RADIUS, STEP)):
                    return 'BLOCKED'
                if not self.bits() & NEAR_CLEAR:
                    return 'NEAR_STOP'
                if result.done():
                    if result.result().status == GoalStatus.STATUS_SUCCEEDED:
                        return 'DONE'
                    # In a controller failure, detour only if a fresh costmap confirms blockage.
                    return 'CONTROLLER_FAILED'
                if self.raw is not None:
                    msg, self.raw = self.raw, None
                    if all(map(math.isfinite, (msg.linear.x, msg.linear.y, msg.angular.z))):
                        self.send(msg)
                    else:
                        raise StopTrial('Lệnh điều khiển không hợp lệ.')
            raise StopTrial('ROS đã dừng.')
        finally:
            self.closed()
            if sub is not None:
                self.destroy_subscription(sub)
            self.drain(handle, result)

    def find_detour(self, start, grid, station, blocked_end):
        self.state('PLAN_DETOUR', f's={station:.2f} đoạn chắn tới s={blocked_end:.2f}')
        deadline = time.monotonic() + MAX_SEARCH
        for i, entry in enumerate(candidates(self.route, grid, blocked_end, ENTRY_STEP, LOOK_AHEAD,
                                            RADIUS, STEP, MAX_CANDIDATES), 1):
            self.require_held()
            if time.monotonic() >= deadline:
                break
            target = self.route.at(entry)
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal, goal.use_start = self.pose_msg(start), self.pose_msg(target), True
            goal.planner_id = 'GridBased'
            self.state('CANDIDATE', f'{i}/{MAX_CANDIDATES} s={entry:.2f}')
            handle, result = self.request(self.planner, goal, min(deadline, time.monotonic() + 1.5))
            if handle is None:
                continue
            try:
                if not self.until(result, deadline):
                    raise StopTrial('Hết thời hạn tìm đường vòng.')
                reply = result.result()
            finally:
                self.drain(handle, result)
            self.require_held()
            data = self.snapshot()
            if data is None:
                return None
            live_pose, live_grid = data[:2]
            if reply.status != GoalStatus.STATUS_SUCCEEDED:
                continue
            msg = reply.result.path
            if msg.header.frame_id != 'map' or len(msg.poses) < 2:
                continue
            try:
                poses = [pose_from_msg(p.pose) for p in msg.poses]
            except ValueError:
                continue
            if any(not all(map(math.isfinite, (p.x, p.y, p.yaw))) for p in poses):
                continue
            if live_pose.distance(poses[0]) > 0.12 or poses[-1].distance(target) > ENTRY_XY:
                continue
            poses[-1] = Pose(poses[-1].x, poses[-1].y, target.yaw)
            detour = Route(poses)
            if (not math.isfinite(detour.length) or detour.length <= 0
                    or not segment_clear(live_grid, live_pose, poses[0], RADIUS, STEP)
                    or blocked_interval(detour, live_grid, 0, detour.length, RADIUS, STEP)
                    or not segment_clear(live_grid, poses[-1], target, RADIUS, STEP)
                    or blocked_interval(self.route, live_grid, entry, entry + LOOK_AHEAD, RADIUS, STEP)):
                continue
            return entry, detour
        raise StopTrial('Không có đường nhập lại tuyến trong giới hạn tìm kiếm.')

    def run(self):
        self.state('WAIT_L1')
        arm_deadline = time.monotonic() + 60.0
        while not self.bits() & HELD:
            self.spin()
            if not rclpy.ok() or time.monotonic() >= arm_deadline:
                raise StopTrial('Chưa nhận được L1.')
        run_trial(self)

    @staticmethod
    def running():
        return rclpy.ok()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--validate-route', action='store_true')
    args = parser.parse_args()
    try:
        route = load_route('/results/selected_follow_path.json')
    except (OSError, ValueError) as error:
        raise SystemExit(f'Không có tuyến thử hợp lệ trong RViz. {error}') from error
    if args.validate_route:
        return 0
    rclpy.init()
    node = Supervisor(route)
    try:
        node.run()
        return 0
    except (KeyboardInterrupt, StopTrial) as error:
        node.state('LOCKED', str(error))
        return 1
    finally:
        if rclpy.ok():
            node.closed()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
