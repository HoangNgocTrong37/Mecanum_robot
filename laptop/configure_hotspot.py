#!/usr/bin/python3
"""Configure the fixed Mecanum-Robot hotspot with highest priority.

Auto-detects the laptop Wi-Fi AP interface and loads the robot's fixed SSID,
password, IPs, and Jetson MAC from the bundled credentials file so the customer
does not need to type interface names or Wi-Fi credentials.
"""
import argparse
import json
import os
from pathlib import Path
import secrets
import subprocess

import dbus

DEFAULT_JETSON_MAC = '58:04:4f:21:72:ac'
HOTSPOT_PRIORITY = '999'


def command(*args):
    return subprocess.check_output(args, text=True).strip()


def detect_ap_interface():
    """Auto-select a Wi-Fi adapter that supports AP mode (preferring built-in)."""
    lines = command('nmcli', '-t', '-f', 'DEVICE,TYPE', 'device', 'status').splitlines()
    wifi_devs = [line.split(':', 1)[0] for line in lines if line.endswith(':wifi')]
    if not wifi_devs:
        raise SystemExit('Không tìm thấy card Wi-Fi nào trên máy.')
    ap_devs = []
    for dev in wifi_devs:
        try:
            ap = command('nmcli', '-g', 'WIFI-PROPERTIES.AP', 'device', 'show', dev).strip().lower()
            if ap == 'yes':
                ap_devs.append(dev)
        except subprocess.CalledProcessError:
            continue
    candidates = ap_devs or wifi_devs
    # Prefer built-in PCIe Wi-Fi (e.g. wlp*) over USB dongles (wlx*)
    candidates.sort(key=lambda d: (d.startswith('wlx'), d))
    return candidates[0]


def verify_uplink(interface):
    subprocess.check_call(['curl', '-4', '--interface', interface, '--fail',
        '--connect-timeout', '6', '--max-time', '15', '-sS', '-o', '/dev/null',
        'https://example.com'])


def load_credentials(cli_path, local_path):
    bundled = Path(__file__).resolve().parent / 'robot_network_credentials.json'
    for candidate in (cli_path, bundled, local_path):
        if candidate is not None and candidate.exists():
            return json.loads(candidate.read_text()), candidate
    return {'ssid': 'Mecanum-Robot', 'password': secrets.token_urlsafe(18),
            'laptop_ip': '192.168.50.1', 'jetson_ip': '192.168.50.2',
            'jetson_wifi_mac': DEFAULT_JETSON_MAC}, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ap-interface', default='',
                        help='Wi-Fi interface for hotspot (auto-detected if omitted)')
    parser.add_argument('--uplink-interface', default='',
                        help='Optional second interface for simultaneous Internet')
    parser.add_argument('--jetson-mac', default='',
                        help='Jetson Wi-Fi MAC (defaults to bundled/robot MAC)')
    parser.add_argument('--credentials', type=Path, default=None,
                        help='Optional path to robot network JSON')
    parser.add_argument('--start', action='store_true')
    args = parser.parse_args()

    ap_interface = args.ap_interface.strip() or detect_ap_interface()
    uplink = args.uplink_interface.strip()
    if uplink:
        if ap_interface == uplink:
            raise SystemExit('Hotspot và Internet song song cần hai adapter riêng; bỏ --uplink-interface nếu máy chỉ có 1 Wi-Fi.')
        verify_uplink(uplink)

    folder = Path.home() / '.config/mecanum'
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    folder.chmod(0o700)
    path = folder / 'network.json'

    config, source = load_credentials(args.credentials, path)
    jetson_mac = args.jetson_mac.strip() or config.get('jetson_wifi_mac') or DEFAULT_JETSON_MAC
    uplink_profile = command('nmcli', '-g', 'GENERAL.CONNECTION', 'device', 'show', uplink) if uplink else ''
    config.update({
        'ssid': config.get('ssid', 'Mecanum-Robot'),
        'laptop_ip': config.get('laptop_ip', '192.168.50.1'),
        'jetson_ip': config.get('jetson_ip', '192.168.50.2'),
        'ap_interface': ap_interface,
        'uplink_interface': uplink,
        'jetson_wifi_mac': jetson_mac,
        'uplink_profile': uplink_profile,
    })

    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as output:
        json.dump(config, output, indent=2)
        output.write('\n')
    path.chmod(0o600)

    name = 'Mecanum-Hotspot'
    exists = subprocess.run(['nmcli', '-g', 'connection.uuid', 'connection', 'show', name],
                            capture_output=True, text=True)
    if exists.returncode:
        subprocess.check_call(['nmcli', 'connection', 'add', 'type', 'wifi',
            'con-name', name, 'ifname', ap_interface, 'ssid', config['ssid'],
            'connection.autoconnect', 'yes'])
    subprocess.check_call(['nmcli', 'connection', 'modify', name,
        'connection.interface-name', ap_interface,
        '802-11-wireless.ssid', config['ssid'], '802-11-wireless.mode', 'ap',
        '802-11-wireless.band', 'bg', '802-11-wireless.channel', '6',
        '802-11-wireless.powersave', '2', '802-11-wireless.cloned-mac-address', 'permanent',
        '802-11-wireless-security.key-mgmt', 'wpa-psk',
        '802-11-wireless-security.proto', 'rsn',
        '802-11-wireless-security.pairwise', 'ccmp',
        '802-11-wireless-security.group', 'ccmp',
        'ipv4.method', 'shared', 'ipv4.addresses', config['laptop_ip'] + '/24',
        'ipv4.never-default', 'yes', 'ipv6.method', 'disabled',
        'connection.autoconnect', 'yes',
        'connection.autoconnect-priority', HOTSPOT_PRIORITY])

    # Set WPA2 password securely via NetworkManager D-Bus without exposing it in argv.
    bus = dbus.SystemBus()
    manager = dbus.Interface(bus.get_object('org.freedesktop.NetworkManager',
        '/org/freedesktop/NetworkManager/Settings'), 'org.freedesktop.NetworkManager.Settings')
    profile_uuid = command('nmcli', '-g', 'connection.uuid', 'connection', 'show', name)
    remote = dbus.Interface(bus.get_object('org.freedesktop.NetworkManager',
        manager.GetConnectionByUuid(profile_uuid)),
        'org.freedesktop.NetworkManager.Settings.Connection')
    settings = remote.GetSettings()
    settings['802-11-wireless-security']['psk'] = dbus.String(config['password'])
    settings['802-11-wireless-security']['psk-flags'] = dbus.UInt32(0)
    remote.Update(settings)

    src_note = f' (từ {source.name})' if source else ' (mật khẩu mới)'
    print(f"Đã cố định hotspot {config['ssid']} trên {ap_interface} (ưu tiên {HOTSPOT_PRIORITY}){src_note}.")

    if not args.start:
        return

    previous = command('nmcli', '-g', 'GENERAL.CONNECTION', 'device', 'show', ap_interface)
    try:
        subprocess.check_call(['nmcli', '--wait', '25', 'connection', 'up', name,
                               'ifname', ap_interface])
        if uplink:
            verify_uplink(uplink)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
        if previous not in ('', '--', name):
            subprocess.run(['nmcli', '--wait', '20', 'connection', 'up', previous,
                            'ifname', ap_interface])
        raise
    print(f"Hotspot {config['ssid']} đã bật tại {config['laptop_ip']}; Jetson cố định: {config['jetson_ip']}.")


if __name__ == '__main__':
    main()
