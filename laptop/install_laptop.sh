#!/usr/bin/env bash
# One-time setup. Routine operation uses the Mecanum Robot application icon.
set -e -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
address=192.168.50.2
account=trong
key="$HOME/.ssh/mecanum_robot_ed25519"
pair=false
deps=false
deps_only=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --host) address="$2"; shift 2 ;;
        --user) account="$2"; shift 2 ;;
        --key) key="$2"; shift 2 ;;
        --pair) pair=true; shift ;;
        --install-deps) deps=true; shift ;;
        --deps-only) deps=true; deps_only=true; shift ;;
        *) echo 'install_laptop.sh [--host IP] [--user USER] [--key PATH] [--pair] [--install-deps] [--deps-only]' >&2; exit 2 ;;
    esac
done
source /etc/os-release
case "$VERSION_ID" in
    24.04) distro=jazzy ;;
    22.04) distro=humble ;;
    *) echo 'Bộ cài dành cho Ubuntu 24.04 hoặc 22.04. Xem docs/LAPTOP_LINUX_VI.md.' >&2; exit 1 ;;
esac
if $deps; then
    sudo apt-get update
    sudo apt-get install -y curl software-properties-common
    sudo add-apt-repository -y universe
    if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
        # Official ROS repository bootstrap; executes only with --install-deps.
        source_version=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
            https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
        source_version="${source_version##*/}"
        source_package=$(mktemp --suffix=.deb)
        curl -fL -o "$source_package" \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$source_version/ros2-apt-source_$source_version.${UBUNTU_CODENAME:-$VERSION_CODENAME}_all.deb"
        sudo dpkg -i "$source_package"
        rm -f -- "$source_package"
    fi
    sudo apt-get update
    sudo apt-get install -y "ros-$distro-rviz2" "ros-$distro-rviz-common" \
        "ros-$distro-rmw-fastrtps-cpp" "ros-$distro-rclpy" "ros-$distro-rclcpp" \
        "ros-$distro-tf2-ros" "ros-$distro-nav-msgs" "ros-$distro-visualization-msgs" \
        "ros-$distro-pluginlib" python3-colcon-common-extensions python3-dbus \
        build-essential cmake qtbase5-dev openssh-client network-manager curl joystick
fi
setup="/opt/ros/$distro/setup.bash"
if [[ ! -r "$setup" ]]; then
    echo "Cần cài ROS 2 $distro theo docs/LAPTOP_LINUX_VI.md trước." >&2
    exit 1
fi
source "$setup"
mkdir -p "$HOME/.cache/mecanum"
exec 8>"$HOME/.cache/mecanum/rviz.lock"
if ! flock -n 8; then
    echo 'Đóng Mecanum Robot trước khi cài/cập nhật, rồi chạy lại bộ cài.' >&2
    exit 1
fi
if pgrep -x rviz2 >/dev/null; then
    echo 'Đóng RViz trước khi cài/cập nhật plugin, rồi chạy lại bộ cài.' >&2
    exit 1
fi
command -v colcon >/dev/null
command -v nmcli >/dev/null
python3 -c 'import rclpy; from visualization_msgs.msg import MarkerArray'
if ! $deps_only; then
    if $pair; then
        mkdir -p "$HOME/.ssh"
        chmod 700 "$HOME/.ssh"
        if [[ ! -f "$key" ]]; then
            ssh-keygen -t ed25519 -f "$key" -C mecanum-laptop
        fi
        ssh-copy-id -i "$key.pub" "$account@$address"
    fi
    if [[ ! -r "$key" ]]; then
        echo "Chưa có khóa $key. Chạy lại với --pair hoặc chọn --key." >&2
        exit 1
    fi
    ssh -i "$key" -o BatchMode=yes -o ConnectTimeout=5 -o IPQoS=none \
        "$account@$address" hostname
fi
config="$HOME/.config/mecanum"
mkdir -p "$config"
chmod 700 "$config"
if [[ -f "$config/jetson.env" ]]; then
    cp -p "$config/jetson.env" "$config/jetson.env.backup.$(date +%s)"
fi
{
    printf 'export JETSON_SSH_HOST=${JETSON_SSH_HOST:-%q}\n' "$account@$address"
    printf 'export JETSON_SSH_KEY=${JETSON_SSH_KEY:-%q}\n' "$key"
    printf 'export MECANUM_ROS_SETUP=${MECANUM_ROS_SETUP:-%q}\n' "$setup"
} > "$config/jetson.env"
chmod 600 "$config/jetson.env"
panel="$HOME/.local/share/mecanum_mapping_panel"
colcon --log-base "$panel/log" build --base-paths "$root/rviz_mapping_panel" \
    --build-base "$panel/build" --install-base "$panel/install"
/usr/bin/python3 - "$root" <<'PY'
from pathlib import Path
import shutil
import subprocess
import sys
root = Path(sys.argv[1])
target = Path.home() / '.local/share/applications'
target.mkdir(parents=True, exist_ok=True)
for filename, name, script, args, terminal, icon in [
    ('mecanum-robot.desktop', 'Mecanum Robot', 'robot_rviz.sh', '', False, 'applications-science'),
    ('mecanum-wifi.desktop', 'Wi-Fi Mecanum', 'robot_network.sh', ' on', True, 'network-wireless')]:
    path = str(root / script).replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%')
    entry = ('[Desktop Entry]\nType=Application\nName=' + name + '\n'
             'Exec=/bin/bash "' + path + '"' + args + '\nTerminal=' + str(terminal).lower() +
             '\nIcon=' + icon + '\nCategories=Education;Science;\n')
    output = target / filename
    output.write_text(entry)
    output.chmod(0o755)
    if shutil.which('xdg-user-dir'):
        desktop = Path(subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip())
        if desktop.is_dir() and desktop != Path.home():
            shortcut = desktop / filename
            shutil.copyfile(output, shortcut)
            shortcut.chmod(0o755)
            if shutil.which('gio'):
                subprocess.run(['gio', 'set', str(shortcut), 'metadata::trusted', 'true'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
PY
if $deps_only; then
    echo 'Đã cài xong ROS 2, RViz2, plugin Điều khiển robot và biểu tượng ứng dụng.'
    echo 'Bước tiếp theo: bật hotspot robot, bật nguồn xe rồi chạy: bash laptop/install_laptop.sh --pair'
else
    echo 'Đã cài ứng dụng Mecanum Robot và Wi-Fi Mecanum trong menu ứng dụng.'
    echo 'Mở Mecanum Robot; các thao tác còn lại thực hiện trên RViz.'
fi
