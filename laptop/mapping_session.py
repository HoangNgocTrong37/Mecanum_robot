"""Open an SSH-controlled, disposable SLAM session in the Jetson container."""
import os
from pathlib import Path
import shlex


def main():
    worker = Path(__file__).resolve().parents[1] / 'jetson/navigation/mapping_session_worker.py'
    shell = ('source /opt/ros/humble/setup.bash && '
             'source /results/rf2o_ws/install/setup.bash && exec python3 -u -c "$1"')
    command = shlex.join([
        'docker', 'exec', '-i', '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml',
        'lidar-ros', 'bash', '-c', shell, 'mapping', worker.read_text(),
    ])
    argv = [
        'ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
        '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
        '-i', os.path.expanduser(os.environ.get('JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
        os.environ.get('JETSON_SSH_HOST', 'trong@192.168.1.112'), command,
    ]
    os.execvp(argv[0], argv)


if __name__ == '__main__':
    main()
