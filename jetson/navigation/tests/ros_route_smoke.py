"""Run ONLY in a disposable container with /results sandbox and NO device mounts.

Exercises real Humble action messages, initialpose forwarding and mandatory goals.
It simulates localization/action success; it does not validate robot motion.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


def main():
    if os.path.exists('/dev/esp32') or os.path.exists('/dev/rplidar'):
        raise SystemExit('Refuse test: hardware device is exposed to this container.')
    rclpy.init()
    node = rclpy.create_node('delivery_fake_navigation')
    broadcaster = TransformBroadcaster(node)
    enabled = node.create_publisher(Bool, '/nav2_follow_enable', 1)
    received = []
    initial = []
    starts = []
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', initial.append, 1)

    def pulse():
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        enabled.publish(Bool(data=True))

    node.create_timer(.04, pulse)

    def compute(handle):
        request = handle.request
        starts.append((request.use_start, request.start.pose.position.x, request.start.pose.position.y))
        result = ComputePathToPose.Result()
        start = request.start if request.use_start else PoseStamped()
        start.header.frame_id = 'map'
        start.pose.orientation.w = 1.0
        result.path.header.frame_id = 'map'
        result.path.poses = [start, request.goal]
        handle.succeed()
        return result

    def navigate(handle):
        p = handle.request.pose.pose
        received.append([p.position.x, p.position.y,
                         2 * math.atan2(p.orientation.z, p.orientation.w)])
        handle.succeed()
        return NavigateToPose.Result()

    planner = ActionServer(node, ComputePathToPose, '/compute_path_to_pose', compute)
    navigator = ActionServer(node, NavigateToPose, '/navigate_to_pose', navigate)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    stream = subprocess.Popen([sys.executable, '-u', '/results/stream_map.py'],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def send(command):
        stream.stdin.write(json.dumps(command) + '\n')
        stream.stdin.flush()

    def wait_for(predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = stream.stdout.readline()
            if not line:
                raise RuntimeError('Stream exited unexpectedly')
            data = json.loads(line)
            if predicate(data):
                return data
        raise RuntimeError('Timed out waiting for stream reply')

    try:
        wait_for(lambda d: d.get('localized'))
        time.sleep(1.0)
        send({'initial_pose': [.1, .2, .3], 'covariance': [0.0] * 36})
        wait_for(lambda d: 'AMCL' in d.get('status', ''))
        time.sleep(.3)
        assert initial and abs(initial[-1].pose.pose.position.x - .1) < 1e-6
        points = [[.5, 0.0, 0.0], [.5, .5, math.pi/2]]
        send({'route': points, 'revision': 'smoke'})
        wait_for(lambda d: d.get('route_ready') and d.get('revision') == 'smoke')
        route = json.loads(Path('/results/selected_route.json').read_text())
        assert route['waypoints'] == points, route
        assert starts == [(False, 0.0, 0.0), (True, .5, 0.0)], starts
        check = subprocess.run([sys.executable, '/results/follow_selected.py',
                                '--validate-route', '--rviz-control'], timeout=15)
        assert check.returncode == 0
        run = subprocess.run([sys.executable, '/results/follow_selected.py', '--rviz-control'],
                              timeout=25)
        assert run.returncode == 0
        assert len(received) == 2, received
        for expected, actual in zip(points, received):
            assert all(abs(a-b) < 1e-6 for a,b in zip(expected, actual)), received
        send({'clear': True})
        wait_for(lambda d: d.get('status') == 'Đã xóa tuyến.')
        assert not Path('/results/selected_route.json').exists()
        print('PASS: initialpose, chained preview, ordered goals/headings, route clearing; NO hardware.')
    finally:
        stream.stdin.close()
        try:
            stream.wait(timeout=5)
        except subprocess.TimeoutExpired:
            stream.kill()
            stream.wait()
        executor.shutdown()
        thread.join(timeout=2)
        planner.destroy()
        navigator.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
