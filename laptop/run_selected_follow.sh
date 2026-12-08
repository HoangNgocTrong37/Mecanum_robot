#!/usr/bin/env bash
set -euo pipefail
laptop_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
key="${JETSON_SSH_KEY:-$HOME/.ssh/jetson_codex_ed25519}"
mode=--follow
program=follow_selected.py
case "${1:-}" in
    '') ;;
    --detour) mode=--detour; program=route_supervisor.py ;;
    *) echo 'Usage: run_selected_follow.sh [--detour]' >&2; exit 2 ;;
esac
connection=(ssh -i "$key" -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=6
    "${JETSON_SSH_HOST:-trong@192.168.1.112}")
run_trial() {
    exec "${connection[@]}" "docker exec -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros bash -c 'source /opt/ros/humble/setup.bash && exec python3 /results/$program ${1:-}'"
}
(run_trial --validate-route)
run_trial &
trial=$!
python3 "$laptop_dir/gamepad_drive.py" "$mode" &
gamepad=$!
trap 'kill -TERM "$gamepad" 2>/dev/null || true; kill -TERM "$trial" 2>/dev/null || true; wait "$gamepad" "$trial" 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM
wait -n "$trial" "$gamepad"
