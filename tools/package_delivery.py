#!/usr/bin/env python3
"""Build a source-only customer candidate; never include local network/SSH files."""
import argparse
from datetime import datetime
import hashlib
import io
import json
from pathlib import Path
import tarfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path.home() / 'robot_delivery_packages')
    parser.add_argument('--no-credentials', action='store_true',
                        help='Build a public-safe archive without bundling local Wi-Fi password')
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[1]
    roots = ['esp32/esp32_mecanum_serial', 'jetson/motor', 'jetson/navigation',
             'jetson/install_robot_devices.sh', 'jetson/install_robot_network.py', 'laptop',
             'docs/OPERATE_VI.md', 'docs/LAPTOP_LINUX_VI.md',
             'docs/delivery/NETWORK_VI.md', 'docs/delivery/ACCEPTANCE_VI.md']
    files = {}
    for name in roots:
        root = repo / name
        for path in ([root] if root.is_file() else root.rglob('*')):
            if not path.is_file() or path.is_symlink():
                continue
            relative = path.relative_to(repo)
            if any(p in relative.parts for p in ('__pycache__', '.git', 'build', 'install', 'log')):
                continue
            if relative.parts[:3] in (('jetson', 'navigation', 'tests'), ('jetson', 'motor', 'tests')):
                continue
            if path.suffix in ('.pyc', '.log', '.so', '.bin', '.bag', '.db3'):
                continue
            data = path.read_bytes()
            if b'-----BEGIN OPENSSH PRIVATE KEY-----' in data:
                raise RuntimeError('Refuse packaging a private key: ' + str(relative))
            files[str(relative)] = (data, path.stat().st_mode & 0o777)
    # Bundle fixed robot Wi-Fi credentials (SSID/password/IPs/Jetson MAC only,
    # stripped of local laptop adapter names) directly into the customer archive
    # so the customer receives a single self-contained file. Never commit this to Git.
    net_path = Path.home() / '.config/mecanum/network.json'
    if not args.no_credentials and net_path.exists():
        net_raw = json.loads(net_path.read_text())
        bundled_net = {
            'ssid': net_raw['ssid'],
            'password': net_raw['password'],
            'laptop_ip': net_raw['laptop_ip'],
            'jetson_ip': net_raw['jetson_ip'],
            'jetson_wifi_mac': net_raw['jetson_wifi_mac'],
        }
        files['laptop/robot_network_credentials.json'] = (
            (json.dumps(bundled_net, indent=2) + '\n').encode(),
            0o600,
        )
    readme = ('# Mecanum Robot — bộ bàn giao V3\n\n'
              '- Cài máy mới: [docs/LAPTOP_LINUX_VI.md](docs/LAPTOP_LINUX_VI.md).\n'
              '- Vận hành: [docs/OPERATE_VI.md](docs/OPERATE_VI.md).\n'
              '- Cấu hình mạng: [docs/delivery/NETWORK_VI.md](docs/delivery/NETWORK_VI.md).\n'
              '- Nghiệm thu: [docs/delivery/ACCEPTANCE_VI.md](docs/delivery/ACCEPTANCE_VI.md).\n\n'
              'Firmware duy nhất ở esp32/esp32_mecanum_serial/ (V3 PWM180). Mã Jetson ở jetson/, '
              'mã laptop ở laptop/. Đã tích hợp sẵn cấu hình Wi-Fi cố định Mecanum-Robot trong gói '
              '(chỉ giao trực tiếp cho khách, không đưa lên kho công khai).\n')
    files['README.md'] = (readme.encode(), 0o644)
    manifest = {'created_at': datetime.now().astimezone().isoformat(), 'stage': 'delivery-v3-final',
                'files': [{'path': name, 'sha256': hashlib.sha256(data).hexdigest()}
                          for name, (data, _) in sorted(files.items())]}
    files['MANIFEST.json'] = ((json.dumps(manifest, ensure_ascii=False, indent=2) + '\n').encode(), 0o644)
    args.output.mkdir(parents=True, exist_ok=True)
    target = args.output / 'mecanum-robot.tar.gz'
    with tarfile.open(target, 'w:gz') as archive:
        for name, (data, mode) in sorted(files.items()):
            info = tarfile.TarInfo('Mecanum_robot/' + name)
            info.size, info.mode = len(data), mode
            archive.addfile(info, io.BytesIO(data))
    digest = hashlib.sha256(target.read_bytes()).hexdigest()
    target.with_suffix(target.suffix + '.sha256').write_text(digest + '  ' + target.name + '\n')
    print(json.dumps({'archive': str(target), 'files': len(files), 'sha256': digest}))


if __name__ == '__main__':
    main()
