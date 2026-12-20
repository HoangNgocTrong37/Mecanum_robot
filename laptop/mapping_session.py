"""Open an SSH-controlled, disposable SLAM session in the Jetson container."""
import os
from pathlib import Path
import shlex


def main():
    worker = Path(__file__).resolve().parents[1] / 'jetson/navigation/mapping_session_worker.py'
    shell = ('source /opt/ros/humble/setup.bash && '
             'source /results/rf2o_ws/install/setup.bash && exec python3 -u -c "$1"')
    launch = shlex.join([
        'docker', 'exec', '-i', '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml',
        'lidar-ros', 'bash', '-c', shell, 'mapping',
    ]) + ' "$1"'
    prepare = """
set -euo pipefail
exec 9>"$HOME/lidar_test/.rviz-session.lock"
if ! flock -n 9; then
    echo 'ERROR Đang có một phiên quét từ RViz khác.'
    exit 1
fi
motor=$(docker ps -q --filter 'name=^/mecanum-gamepad$' --filter 'name=^/mecanum-bridge$' --filter 'name=^/mecanum-nav2-bridge$')
if [[ -n "$motor" ]]; then
    echo 'ERROR Hãy dừng lượt chạy và tắt tay cầm trước khi tạo bản đồ mới.'
    exit 1
fi
docker stop --time 5 lidar-ros >/dev/null
python3 "$HOME/lidar_test/ensure_lidar_container.py"
lidar_path=${LIDAR_DEVICE:-/dev/robot_lidar}
device=$(readlink -e -- "$lidar_path") || {
    echo 'ERROR Jetson chưa nhận LiDAR USB.'
    exit 1
}
[[ -c "$device" ]]
mapped=$(docker inspect -f '{{(index .HostConfig.Devices 0).PathOnHost}}' lidar-ros)
if [[ "$device" != "$mapped" ]]; then
    echo 'ERROR Cổng LiDAR đã đổi. Cần cập nhật ánh xạ container lidar-ros.'
    exit 1
fi
echo 'STATUS Đang dừng phiên LiDAR và Nav2 cũ.'
docker start lidar-ros >/dev/null
echo 'STATUS Đang mở phiên quét bản đồ mới.'
""" + launch
    command = shlex.join(['bash', '-c', prepare, 'mapping', worker.read_text()])
    argv = [
        'ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
        '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
        '-i', os.path.expanduser(os.environ.get('JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
        os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson'), command,
    ]
    os.execvp(argv[0], argv)


if __name__ == '__main__':
    main()
