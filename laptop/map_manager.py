"""Expose the Jetson map catalog to the RViz panel as JSON lines."""
import os
from pathlib import Path
import shlex
import subprocess
import sys


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('list', 'load'):
        raise SystemExit('map_manager.py list|load [relative-map-path]')
    source = (Path(__file__).resolve().parents[1] / 'jetson/navigation/manage_maps.py').read_text()
    command = shlex.join(['python3', '-c', source, *sys.argv[1:]])
    return subprocess.call(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
        '-o', 'IPQoS=none', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
        '-i', os.path.expanduser(os.environ.get('JETSON_SSH_KEY', '~/.ssh/jetson_codex_ed25519')),
        os.environ.get('JETSON_SSH_HOST', 'mecanum-jetson'), command])


if __name__ == '__main__':
    raise SystemExit(main())
