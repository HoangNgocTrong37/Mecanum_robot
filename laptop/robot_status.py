"""Read device presence without opening serial ports or starting containers."""
import json
import os
from pathlib import Path
import subprocess


def main():
    gamepad = any(Path('/dev/input').glob('js*'))
    command = ('python3 -c ' + "'import json,os; print(json.dumps({\"jetson\":True,"
               '\"lidar\":os.path.exists(\"/dev/robot_lidar\"),'
               '\"esp32\":os.path.exists(\"/dev/robot_esp32\")}))' + "'")
    try:
        result = subprocess.run(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
            '-o', 'IPQoS=none', '-i', os.path.expanduser(os.environ.get(
                'JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
            os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson'), command],
            capture_output=True, text=True, timeout=5)
        data = json.loads(result.stdout) if result.returncode == 0 else {'jetson': False}
    except (OSError, ValueError, subprocess.TimeoutExpired):
        data = {'jetson': False}
    print(json.dumps(dict(data, gamepad=gamepad)), flush=True)


if __name__ == '__main__':
    main()
