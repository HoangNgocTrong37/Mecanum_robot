#!/usr/bin/env bash
set -euo pipefail
case "${1:-status}" in
    on)
        mapfile -t network_fields < <(/usr/bin/python3 -c 'import json,pathlib; p=pathlib.Path.home()/".config/mecanum/network.json"; d=json.loads(p.read_text()) if p.exists() else {}; print(d.get("uplink_interface", "")); print(d.get("uplink_profile", "Mecanum-Uplink"))')
        uplink="${network_fields[0]:-}"
        uplink_profile="${network_fields[1]:-Mecanum-Uplink}"
        if [[ -n "$uplink" ]] && [[ $(nmcli -g GENERAL.STATE device show "$uplink" 2>/dev/null) != 100* ]]; then
            if ! nmcli --wait 8 connection up "$uplink_profile" ifname "$uplink"; then
                echo 'Chưa có Internet USB Wi-Fi; mạng riêng robot vẫn có thể hoạt động.' >&2
            fi
        fi
        if ! nmcli -t -f NAME connection show --active | grep -qx Mecanum-Hotspot; then
            nmcli --wait 25 connection up Mecanum-Hotspot
        fi
        echo 'Wi-Fi robot đã bật. Laptop: 192.168.50.1; Jetson cấu hình: 192.168.50.2.'
        ;;
    off) nmcli connection down Mecanum-Hotspot ;;
    status) nmcli -f DEVICE,TYPE,STATE,CONNECTION device status ;;
    *) echo 'Cách dùng: robot_network.sh [on|off|status]' >&2; exit 2 ;;
esac
