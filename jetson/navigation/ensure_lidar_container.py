#!/usr/bin/env python3
"""Repair a stopped LiDAR container's USB mapping without starting any process."""
import argparse
import fcntl
import http.client
import json
import os
import stat
import subprocess
import time
from pathlib import Path
from urllib.parse import quote


class DockerConnection(http.client.HTTPConnection):
    def connect(self):
        import socket
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(30)
        self.sock.connect('/var/run/docker.sock')


def request(method, path, body=None):
    connection = DockerConnection('localhost')
    payload = None if body is None else json.dumps(body).encode()
    connection.request(method, path, payload, {'Content-Type': 'application/json'})
    response = connection.getresponse()
    data = response.read()
    connection.close()
    if response.status >= 300:
        raise RuntimeError('Docker {}: {}'.format(response.status, data.decode()))
    return json.loads(data) if data else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Report only; do not change containers')
    parser.add_argument('--runtime-image', help='Restore from an explicitly selected complete runtime image')
    args = parser.parse_args()
    path = Path(os.environ.get('LIDAR_DEVICE', '/dev/robot_lidar'))
    try:
        device = path.resolve(strict=True)
    except FileNotFoundError:
        raise RuntimeError('Chưa nhận {}. Kiểm tra USB và cài quy tắc cổng.'.format(path))
    if not stat.S_ISCHR(device.stat().st_mode):
        raise RuntimeError('Cổng LiDAR không phải thiết bị ký tự')
    lock_path = Path.home() / 'lidar_test/.lidar-container.lock'
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        old = request('GET', '/containers/lidar-ros/json')
        devices = old['HostConfig'].get('Devices') or []
        mapped = [d for d in devices if d['PathInContainer'] == '/dev/rplidar']
        correct = len(mapped) == 1 and Path(mapped[0]['PathOnHost']).resolve() == device
        if correct and old['State']['Running']:
            probe = subprocess.run(['docker', 'exec', 'lidar-ros', 'stat', '-c', '%t:%T',
                                    '/dev/rplidar'], stdout=subprocess.PIPE, universal_newlines=True)
            rdev = device.stat().st_rdev
            correct = probe.returncode == 0 and probe.stdout.strip() == '{:x}:{:x}'.format(
                os.major(rdev), os.minor(rdev))
        if correct and not args.runtime_image:
            print('LiDAR: {} → /dev/rplidar; ánh xạ đúng.'.format(device))
            return
        if args.check:
            raise RuntimeError('Ánh xạ LiDAR cũ; cần tạo lại container đang dừng.')
        if old['State']['Running']:
            raise RuntimeError('Dừng phiên LiDAR trước khi sửa ánh xạ USB.')
        if any(m['Type'] != 'bind' for m in old.get('Mounts', [])):
            raise RuntimeError('Container có volume khác bind mount; cần kiểm tra trước khi tạo lại.')
        body = old['Config'].copy()
        body.pop('Hostname', None)
        body['HostConfig'] = old['HostConfig'].copy()
        body['HostConfig']['Devices'] = [
            d for d in devices if d['PathInContainer'] != '/dev/rplidar'
        ] + [{'PathOnHost': str(device), 'PathInContainer': '/dev/rplidar',
              'CgroupPermissions': 'rwm'}]
        if args.runtime_image:
            body['Image'] = args.runtime_image
        else:
            # Runtime packages may have been installed in the container layer.
            # Preserve that layer as well as mounts/config before replacing it.
            snapshot = request('POST', '/commit?container=lidar-ros&repo=mecanum-runtime&tag=usb-{}&pause=false'.format(
                int(time.time() * 1000000)))
            body['Image'] = snapshot['Id']
        backup = 'lidar-ros-usb-backup-{}'.format(int(time.time() * 1000000))
        request('POST', '/containers/lidar-ros/rename?name=' + quote(backup))
        try:
            request('POST', '/containers/create?name=lidar-ros', body)
        except Exception:
            request('POST', '/containers/{}/rename?name=lidar-ros'.format(backup))
            raise
        print('Đã sửa LiDAR → {}; giữ container cũ {}. Chưa khởi động.'.format(device, backup))


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        raise SystemExit(str(error))
