#!/usr/bin/env bash
set -e -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
state="$HOME/.local/state/mecanum"
mkdir -p "$state"
if nmcli -g connection.id connection show Mecanum-Hotspot >/dev/null 2>&1; then
    bash "$root/robot_network.sh" on >> "$state/network.log" 2>&1 || true
fi
exec bash "$root/view_map.sh" --mapping-panel
