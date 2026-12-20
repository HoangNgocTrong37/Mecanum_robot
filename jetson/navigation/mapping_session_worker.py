"""Manage the RViz mapping session on Humble. Stdin accepts only SAVE or EOF."""
import json
import fcntl
import math
import os
from pathlib import Path
import select
import signal
import re
import subprocess
import sys
import time
from tempfile import NamedTemporaryFile
from datetime import datetime

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def event(tag, detail=''):
    print(f'{tag} {detail}', flush=True)


def child(argv):
    return subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=sys.stderr, stderr=sys.stderr,
                            start_new_session=True)


def stop(proc, sig=signal.SIGINT):
    if proc is None:
        return
    try:
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def new_path(label=""):
    root = Path('/results/rviz_maps')
    root.mkdir(exist_ok=True)
    label = re.sub(r'[^\w-]+', '_', label, flags=re.UNICODE).strip('_')[:60]
    directory = root / (label + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') if label else datetime.now().strftime('map_%Y%m%d_%H%M%S_%f'))
    directory.mkdir()
    return directory / 'map'


def select_navigation_map(filename, initial_pose=None):
    config = Path('/results/nav2_plan.yaml')
    text = config.read_text()
    updated, count = re.subn(r'(?m)^(\s*yaml_filename:)\s*.*$',
                            lambda match: f'{match[1]} {json.dumps(str(filename), ensure_ascii=False)}', text)
    if count != 1:
        raise RuntimeError('Cấu hình Nav2 phải có một yaml_filename.')
    if initial_pose is not None:
        px, py, pyaw = initial_pose
        pose_str = f'{{x: {px:.4f}, y: {py:.4f}, z: 0.0, yaw: {pyaw:.4f}}}'
        updated, _ = re.subn(r'(?m)^(\s*initial_pose:)\s*.*$',
                             lambda match: f'{match[1]} {pose_str}', updated)
    temporary = None
    try:
        with NamedTemporaryFile(mode='w', dir=config.parent, delete=False) as output:
            temporary = Path(output.name)
            output.write(updated)
        temporary.chmod(config.stat().st_mode & 0o777)
        temporary.replace(config)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def start_navigation():
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    for package in ('nav2_amcl', 'nav2_map_server', 'nav2_planner', 'nav2_controller',
                    'nav2_bt_navigator', 'nav2_regulated_pure_pursuit_controller'):
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            raise RuntimeError('Image ROS thiếu {}. Khôi phục image vận hành đầy đủ.'.format(package))
    logs = Path('/results/logs')
    logs.mkdir(exist_ok=True)
    for launch in ('nav2_plan', 'nav2_follow'):
        with (logs / f'{launch}_rviz.log').open('a') as output:
            subprocess.Popen(['ros2', 'launch', f'/results/{launch}.launch.py'],
                             stdin=subprocess.DEVNULL, stdout=output, stderr=output,
                             start_new_session=True)


def matching_pids(pattern):
    res = subprocess.run(['pgrep', '-f', pattern], stdout=subprocess.PIPE,
                         universal_newlines=True, timeout=3)
    if res.returncode != 0:
        return []
    me = os.getpid()
    return [int(p) for p in res.stdout.split() if p.isdigit() and int(p) != me]


def run():
    pattern = ('[r]plidar_node|[r]f2o_laser_odometry_node|[a]sync_slam_toolbox_node|'
               '[l]ocalization_slam_toolbox_node|[p]lanner_server|[c]ontroller_server|/[m]ap_server')
    # Automatically stop any stray LiDAR/SLAM/Nav2 processes left in lidar-ros
    # (excluding this worker's own PID whose -c source contains the regex).
    stray = matching_pids(pattern)
    if stray:
        for pid in stray:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        deadline_kill = time.monotonic() + 3.0
        while time.monotonic() < deadline_kill and matching_pids(pattern):
            time.sleep(0.1)
        for pid in matching_pids(pattern):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.2)
    rclpy.init()
    node = rclpy.create_node('rviz_mapping_session')
    floor = node.get_clock().now().nanoseconds
    last_map = None
    got_scan = False

    def got_map(msg):
        nonlocal last_map
        t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if msg.header.frame_id == 'map' and t >= floor and msg.info.width and msg.info.height:
            last_map = time.monotonic()

    def on_scan(_msg):
        nonlocal got_scan
        got_scan = True

    sub = node.create_subscription(OccupancyGrid, '/map', got_map,
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    scan_sub = node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    def current_slam_pose():
        try:
            tr = tf_buffer.lookup_transform('map', 'base_link', Time())
            p, q = tr.transform.translation, tr.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
                return (p.x, p.y, yaw)
        except Exception:
            pass
        return None
    mapping = saver = None
    base = None
    saved = False
    navigate = False
    buf = bytearray()
    try:
        mapping = child(['ros2', 'launch', '/results/slam_bringup.launch.py'])
        started_at = time.monotonic()
        startup = started_at + 30
        ready = False
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if mapping.poll() is not None:
                raise RuntimeError('Phiên SLAM đã thoát. Kiểm tra log.')
            if not ready and last_map is not None:
                ready = True
                event('READY', 'Đã nhận bản đồ mới.')
            if not ready and not got_scan and now - started_at >= 10.0:
                if not matching_pids('[r]plidar_node'):
                    raise RuntimeError('LiDAR không phản hồi (driver LiDAR thoát/timeout). Kiểm tra dây cắm và nguồn quay của LiDAR.')
            if not ready and now >= startup:
                if not got_scan:
                    raise RuntimeError('LiDAR không trả dữ liệu /scan. Kiểm tra dây cắm và nguồn quay của LiDAR.')
                raise RuntimeError('Hết thời hạn chờ bản đồ mới. Kiểm tra LiDAR và TF.')
            if saver is not None and (saver.poll() is not None or now >= save_deadline):
                if saver.poll() is None:
                    stop(saver)
                files = [base.with_suffix(suffix) for suffix in ('.yaml', '.pgm')]
                if saver.returncode == 0 and all(p.is_file() and p.stat().st_size for p in files):
                    try:
                        select_navigation_map(base.with_suffix('.yaml'), current_slam_pose())
                    except (OSError, RuntimeError) as error:
                        event('SAVE_ERROR', f'Đã lưu bản đồ, nhưng chưa chọn được cho Nav2. {error}')
                        saver = None
                        continue
                    event('SAVED', str(base.with_suffix('.yaml')))
                    saved = True
                else:
                    event('SAVE_ERROR', 'Không lưu đủ YAML và PGM; kiểm tra log.')
                saver = None
            if not select.select([0], [], [], 0)[0]:
                continue
            data = os.read(0, 256)
            if not data:
                break
            buf.extend(data)
            if len(buf) > 512:
                raise RuntimeError('Yêu cầu giao diện không hợp lệ.')
            while b'\n' in buf:
                line, _, rest = buf.partition(b'\n')
                buf[:] = rest
                if line == b'FINISH':
                    if saver is not None:
                        raise RuntimeError('Đợi lưu bản đồ hoàn tất trước khi kết thúc.')
                    navigate = saved
                    break
                if not (line == b'SAVE' or line.startswith(b'SAVE ')) or saver is not None:
                    continue
                label = line[5:].decode('utf-8', errors='replace').strip()
                if last_map is None or now - last_map > 5:
                    event('SAVE_ERROR', 'Bản đồ chưa sẵn sàng hoặc quá hạn.')
                    continue
                try:
                    base = new_path(label)
                    saver = child(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(base), '--fmt', 'pgm'])
                except OSError as error:
                    event('SAVE_ERROR', str(error))
                    continue
                save_deadline = now + 30
                event('SAVING', str(base))
            if navigate:
                break
    finally:
        stop(saver)
        stop(mapping)
        node.destroy_node()
        rclpy.try_shutdown()
    if navigate:
        start_navigation()
        event('NAVIGATION', 'Đã khởi động Nav2 với bản đồ vừa lưu.')


def main():
    try:
        with Path('/results/.rviz-mapping.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            run()
    except BlockingIOError:
        event('ERROR', 'Đã có một phiên lập bản đồ từ RViz.')
        return 1
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        event('ERROR', str(error))
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
