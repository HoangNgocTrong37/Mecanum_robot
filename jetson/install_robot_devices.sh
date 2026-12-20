#!/usr/bin/env bash
# Run once on the Jetson with sudo. Does not start Docker or motor commands.
set -euo pipefail
if [[ $EUID -ne 0 ]]; then
    echo "Chạy: sudo bash $0" >&2
    exit 1
fi
rule=/etc/udev/rules.d/99-z-mecanum-devices.rules
backup="/var/backups/mecanum-devices/$(date +%Y%m%d_%H%M%S)"
install -d -m 700 "$backup"
if [[ -e "$rule" ]]; then cp -a -- "$rule" "$backup/"; fi
cat > "$rule" <<'RULES'
# Fixed USB sockets on this Jetson Nano; identical CP2102 serials cannot identify roles.
# Match ID_PATH (populated by the distribution's earlier serial rules).
SUBSYSTEM=="tty", ENV{ID_VENDOR_ID}=="10c4", ENV{ID_MODEL_ID}=="ea60", ENV{ID_PATH}=="platform-70090000.xusb-usb-0:2:1.0", SYMLINK+="robot_lidar", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", ENV{SYSTEMD_WANTS}=""
SUBSYSTEM=="tty", ENV{ID_VENDOR_ID}=="10c4", ENV{ID_MODEL_ID}=="ea60", ENV{ID_PATH}=="platform-70090000.xusb-usb-0:3.1:1.0", SYMLINK+="robot_esp32", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", ENV{SYSTEMD_WANTS}=""
RULES
chmod 644 "$rule"
# udev 237 (Ubuntu 18.04) does not accept SYMLINK-=. Check the parser before reload.
for path in /dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0 \
            /dev/serial/by-path/platform-70090000.xusb-usb-0:3.1:1.0-port0; do
    if [[ -c "$path" ]]; then
        sys_path=$(udevadm info -q path -n "$path")
        udevadm test "/sys$sys_path" > "$backup/udev-test-$(basename "$(readlink -e "$path")").log" 2>&1
        if grep -F "Invalid rule $rule:" "$backup/udev-test-$(basename "$(readlink -e "$path")").log"; then
            echo "Quy tắc không tương thích udev; xem log ở $backup." >&2
            exit 1
        fi
    fi
done
udevadm control --reload-rules
# Limit the trigger to these two USB endpoints; do not reset either board.
for path in /dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0 \
            /dev/serial/by-path/platform-70090000.xusb-usb-0:3.1:1.0-port0; do
    if [[ -c "$path" ]]; then
        sys_path=$(udevadm info -q path -n "$path")
        udevadm trigger --action=change "/sys$sys_path"
        device=$(basename "$(readlink -e "$path")")
        # Remove only these endpoints from GPSD, leaving unrelated GPS devices alone.
        systemctl stop "gpsdctl@$device.service" 2>/dev/null || true
        if command -v gpsdctl >/dev/null; then gpsdctl remove "/dev/$device" || true; fi
    fi
done
udevadm settle --timeout=10
for device in /dev/robot_lidar /dev/robot_esp32; do
    if [[ ! -c "$device" ]]; then
        echo "Chưa thấy $device. Kiểm tra đúng ổ USB đã đánh dấu." >&2
        exit 1
    fi
    ls -l "$device"
done
echo "Đã cài tên cổng cố định; chưa khởi động động cơ."
