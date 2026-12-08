#!/usr/bin/env bash
set -e -o pipefail
viewer_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=23
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
export MECANUM_LAPTOP_DIR="$viewer_dir"
config="$viewer_dir/jetson_map.rviz"
temp_config=
case "${1:-}" in
    '') ;;
    --mapping-panel)
        overlay="${MECANUM_PANEL_OVERLAY:-$HOME/.local/share/mecanum_mapping_panel/install}"
        if [[ ! -r "$overlay/setup.bash" ]]; then
            echo 'Chưa build panel. Xem hướng dẫn trong README.' >&2
            exit 1
        fi
        source "$overlay/setup.bash"
        temp_config="$(mktemp --suffix=.rviz)"
        sed '/^Panels:$/a\  - Class: mecanum_mapping_panel/Mapping\n    Name: Quét bản đồ' \
            "$config" > "$temp_config"
        config="$temp_config"
        ;;
    *) echo 'Usage: view_map.sh [--mapping-panel]' >&2; exit 2 ;;
esac
python3 "$viewer_dir/relay_map.py" &
relay=$!
cleanup() {
    kill -TERM "$relay" 2>/dev/null || true
    wait "$relay" 2>/dev/null || true
    if [[ -n "$temp_config" ]]; then rm -f -- "$temp_config"; fi
}
trap cleanup EXIT
rviz2 -d "$config"
