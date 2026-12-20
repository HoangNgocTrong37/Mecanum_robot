#!/usr/bin/env python3
"""One-time root setup; credentials are supplied in a private JSON outside the repo."""
import argparse
import configparser
import json
import os
from pathlib import Path
import subprocess
import uuid


def run(*args, **kwargs):
    return subprocess.check_output(args, universal_newlines=True, **kwargs).strip()


def worker(config_file):
    config = json.loads(config_file.read_text())
    interface = config['jetson_interface']
    old = config['rollback_connection']
    timer = 'mecanum-wifi-rollback'
    subprocess.run(['systemctl', 'stop', timer + '.timer', timer + '.service'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.check_call(['systemd-run', '--unit=' + timer, '--on-active=120s',
                           '/usr/bin/nmcli', 'connection', 'up', old, 'ifname', interface])
    try:
        subprocess.check_call(['nmcli', '--wait', '40', 'connection', 'up',
                               'Mecanum-Robot', 'ifname', interface])
        subprocess.check_call(['ping', '-c', '3', '-W', '2', '-I', interface,
                               config['laptop_ip']])
    except subprocess.CalledProcessError:
        print('Chuyển mạng chưa thành công; bộ hẹn giờ sẽ khôi phục mạng cũ.', flush=True)
        raise
    subprocess.check_call(['systemctl', 'stop', timer + '.timer'])
    finalize(config)
    print('Đã kết nối hotspot; Jetson có IP ' + config['jetson_ip'], flush=True)


def finalize(config):
    """Leave the old Wi-Fi available manually, so it cannot capture a boot first."""
    old = config.get('rollback_connection')
    if not old or old == 'Mecanum-Robot':
        raise SystemExit('Thiếu profile mạng cũ trong cấu hình; chưa đổi tự kết nối.')
    active = run('nmcli', '-t', '-f', 'NAME', 'connection', 'show', '--active').splitlines()
    if 'Mecanum-Robot' not in active:
        raise SystemExit('Cần kết nối mạng robot thành công trước khi chốt tự kết nối.')
    subprocess.check_call(['nmcli', 'connection', 'modify', 'Mecanum-Robot',
                           'connection.autoconnect', 'yes', 'connection.autoconnect-priority', '100'])
    subprocess.check_call(['nmcli', 'connection', 'modify', old, 'connection.autoconnect', 'no'])
    print('Jetson sẽ chờ mạng robot; mạng cũ vẫn có thể bật thủ công khi bảo trì.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('--worker', action='store_true')
    parser.add_argument('--finalize', action='store_true')
    args = parser.parse_args()
    if os.geteuid() != 0:
        raise SystemExit('Chạy script này một lần bằng sudo.')
    config_file = args.config.resolve(strict=True)
    if args.finalize:
        finalize(json.loads(config_file.read_text()))
        return
    if args.worker:
        worker(config_file)
        return
    config = json.loads(config_file.read_text())
    matches = [p.name for p in Path('/sys/class/net').iterdir()
               if (p / 'address').read_text().strip().lower() == config['jetson_wifi_mac'].lower()]
    if len(matches) != 1:
        raise SystemExit('Không tìm thấy đúng USB Wi-Fi Jetson theo MAC.')
    interface = matches[0]
    config['jetson_interface'] = interface
    config['rollback_connection'] = run('nmcli', '-g', 'GENERAL.CONNECTION',
                                       'device', 'show', interface)
    if config['rollback_connection'] in ('', '--', 'Mecanum-Robot'):
        raise SystemExit('Cần có kết nối Wi-Fi cũ làm phương án khôi phục khi cài lần đầu.')
    config_file.chmod(0o600)
    config_file.write_text(json.dumps(config, indent=2) + '\n')
    if not 8 <= len(config['password']) <= 63:
        raise SystemExit('Mật khẩu WPA2 cần 8–63 ký tự.')
    keyfile = Path('/etc/NetworkManager/system-connections/Mecanum-Robot')
    if keyfile.exists():
        backup = Path('/var/backups/mecanum-network')
        backup.mkdir(mode=0o700, parents=True, exist_ok=True)
        backup.chmod(0o700)
        saved = backup / ('Mecanum-Robot-' + uuid.uuid4().hex)
        saved.write_bytes(keyfile.read_bytes())
        saved.chmod(0o600)
    settings = configparser.ConfigParser(interpolation=None)
    settings['connection'] = {'id': 'Mecanum-Robot', 'type': 'wifi',
        'uuid': str(uuid.uuid5(uuid.NAMESPACE_DNS, 'mecanum-robot-hotspot-client')),
        'autoconnect': 'true', 'autoconnect-priority': '100'}
    settings['wifi'] = {'mode': 'infrastructure', 'ssid': config['ssid'], 'band': 'bg',
                        'mac-address': config['jetson_wifi_mac'], 'powersave': '2'}
    settings['wifi-security'] = {'key-mgmt': 'wpa-psk', 'proto': 'rsn',
                                 'psk': config['password']}
    settings['ipv4'] = {'method': 'manual',
        'address1': config['jetson_ip'] + '/24,' + config['laptop_ip'],
        'dns': config['laptop_ip'] + ';', 'route-metric': '100'}
    settings['ipv6'] = {'method': 'ignore'}
    fd = os.open(str(keyfile), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as output:
        settings.write(output, space_around_delimiters=False)
    keyfile.chmod(0o600)
    subprocess.check_call(['nmcli', 'connection', 'reload'])
    # The root worker survives the SSH connection closing during the switch.
    subprocess.check_call(['systemd-run', '--unit=mecanum-wifi-switch-' + uuid.uuid4().hex[:8],
        '--on-active=3s', '/usr/bin/python3', str(Path(__file__).resolve()),
        str(config_file), '--worker'])
    print('Đã cài profile; chuyển sang ' + config['ssid'] + ' sau 3 giây.')
    print('Nếu thất bại sẽ tự quay về mạng cũ trong khoảng 2 phút.')


if __name__ == '__main__':
    main()
