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
        ssh -i "${JETSON_SSH_KEY:-$HOME/.ssh/jetson_codex_ed25519}" \
            -o BatchMode=yes -o ConnectTimeout=6 "${JETSON_SSH_HOST:-trong@192.168.1.112}" '
            path=${LIDAR_DEVICE:-/dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0}
            device=$(readlink -e -- "$path")
            if [ ! -c "$device" ]; then
                echo "Jetson chưa nhận LiDAR USB ở $path." >&2
                exit 1
            fi
            mapped=$(docker inspect -f "{{(index .HostConfig.Devices 0).PathOnHost}}" lidar-ros) || exit 1
            if [ "$device" != "$mapped" ]; then
                echo "Cổng LiDAR đã đổi. Cập nhật ánh xạ /dev/rplidar của container lidar-ros." >&2
                exit 1
            fi
            docker start lidar-ros >/dev/null'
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
