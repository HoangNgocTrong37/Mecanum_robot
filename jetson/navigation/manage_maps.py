#!/usr/bin/env python3
"""List or open saved maps on the Jetson host without enabling motor motion."""
import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path.home() / 'lidar_test'


def available_maps():
    result = []
    for path in ROOT.rglob('*.yaml'):
        if any(p in path.parts for p in ('build', 'install', 'param_dumps')):
            continue
        if path.is_symlink() or path.stat().st_size > 10000:
            continue
        text = path.read_text(errors='replace')
        if not any(line.startswith('image:') for line in text.splitlines()) or not any(
            line.startswith('resolution:') for line in text.splitlines()
        ):
            continue
        result.append({'path': str(path.relative_to(ROOT)),
                       'name': (path.parent.name if path.stem == 'map' else path.stem).replace('_', ' '),
                       'modified': path.stat().st_mtime})
    return sorted(result, key=lambda item: item['modified'], reverse=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('list', 'load'))
    parser.add_argument('map', nargs='?')
    args = parser.parse_args()
    if args.action == 'list':
        print(json.dumps({'maps': available_maps()}, ensure_ascii=False), flush=True)
        return
    selected = next((m for m in available_maps() if m['path'] == args.map), None)
    if selected is None:
        raise RuntimeError('Bản đồ không có trong danh sách đã lưu.')
    motor = subprocess.check_output(['docker', 'ps', '--format', '{{.Names}}'],
                                    universal_newlines=True).splitlines()
    if any(n in motor for n in ('mecanum-gamepad', 'mecanum-bridge', 'mecanum-nav2-bridge')):
        raise RuntimeError('Dừng tuyến và tắt tay cầm trước khi đổi bản đồ.')
    with (ROOT / '.rviz-session.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        subprocess.check_call(['docker', 'stop', '--time', '5', 'lidar-ros'], stdout=subprocess.DEVNULL)
        subprocess.check_call([sys.executable, str(ROOT / 'ensure_lidar_container.py')])
        subprocess.check_call(['docker', 'start', 'lidar-ros'],
                              stdout=subprocess.DEVNULL)
        code = ('import sys; sys.path.insert(0,"/results"); '
                'import mapping_session_worker as m; '
                'm.select_navigation_map(sys.argv[1]); m.start_navigation()')
        subprocess.check_call(['docker', 'exec', '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml',
            'lidar-ros', 'bash', '-c',
            'source /opt/ros/humble/setup.bash && source /results/rf2o_ws/install/setup.bash '
            '&& exec python3 -c "$1" "$2"', 'load-map', code, '/results/' + selected['path']])
    print(json.dumps({'loaded': selected['name']}, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(json.dumps({'error': str(error)}, ensure_ascii=False), flush=True)
        raise SystemExit(1)
