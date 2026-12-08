# Chạy xe từ một laptop Linux mới

Hướng dẫn này dùng cho một laptop mới điều khiển chiếc xe đã có Jetson Nano, ESP32 firmware v2 và LiDAR. Laptop chạy RViz cùng giao diện điều khiển. Jetson chạy LiDAR, RF2O, SLAM, AMCL, Nav2 và tầng động cơ trong Docker. Máy mới kết nối Jetson qua SSH.

Các lệnh cài laptop dưới đây dành cho **Ubuntu 24.04 LTS với ROS 2 Jazzy**. Script hiện tại nạp `/opt/ros/jazzy/setup.bash`. Nếu laptop dùng Ubuntu 22.04, Debian, Fedora hoặc bản Linux khác, cần cài môi trường Jazzy phù hợp và điều chỉnh script theo nơi cài ROS trước khi áp dụng. Quy trình này đã được kiểm tra trên cấu hình Jazzy ở laptop và Humble trong Docker ở Jetson, chưa được kiểm tra trên mọi bản phân phối Linux.

Nếu dựng một chiếc xe hoặc Jetson mới từ đầu, hoàn thành phần [Tái tạo trên xe khác](../README.md#tái-tạo-trên-xe-khác) trước. Các thư mục bản đồ, kết quả thử và container Docker được lưu riêng trên Jetson.

## 1. Cài công cụ trên laptop mới

Mở terminal trên **laptop** và xem hệ điều hành.

```bash
cat /etc/os-release
uname -m
```

Với Ubuntu 24.04, cài công cụ và thiết lập locale UTF-8.

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl git openssh-client
sudo locale-gen en_US.UTF-8
sudo update-locale LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe
```

Cài cấu hình kho ROS chính thức, sau đó cài Jazzy và các gói để build bảng RViz.

```bash
ros_source_version=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_source_version}/ros2-apt-source_${ros_source_version}.noble_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-rmw-fastrtps-cpp \
  python3-colcon-common-extensions build-essential cmake qtbase5-dev \
  ros-jazzy-pluginlib ros-jazzy-rviz-common joystick
source /opt/ros/jazzy/setup.bash
python3 -c "import rclpy; from nav_msgs.msg import Path; print('ROS Jazzy OK')"
```

Đối chiếu hướng dẫn cài ROS nếu apt báo thiếu gói hoặc lỗi phụ thuộc. [ROS 2 Jazzy trên Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), [cấu hình kho ROS](https://github.com/ros-infrastructure/ros-apt-source).

Lấy mã nguồn trên **laptop**.

```bash
cd ~
git clone --branch feat/rviz-mecanum-workflow --single-branch \
  https://github.com/HoangNgocTrong37/Mecanum_robot.git
cd ~/Mecanum_robot
```

Các lệnh tiếp theo giả định repo ở `~/Mecanum_robot`. Nếu đã có thư mục này, dùng bản clone hiện có và kiểm tra nhánh bằng `git branch --show-current`.

## 2. Kết nối mạng và tạo khóa SSH cho laptop mới

Laptop và Jetson cần liên lạc được qua mạng. Trên Jetson, dùng `hostname -I` để xem IP nếu cần. Ví dụ xe hiện tại dùng tài khoản `trong`, IP `192.168.1.112`. Thay hai giá trị này theo xe và mạng thực tế.

Trên **laptop**, tạo cấu hình kết nối bên ngoài repo.

```bash
mkdir -p ~/.config/mecanum
cat > ~/.config/mecanum/jetson.env <<'EOF'
export JETSON_SSH_HOST=trong@192.168.1.112
export JETSON_SSH_KEY="$HOME/.ssh/jetson_mecanum_ed25519"
EOF
source ~/.config/mecanum/jetson.env
```

Tạo một key riêng trên máy mới. Nếu đường dẫn key đã tồn tại, dùng key đó hoặc chọn tên khác trong cấu hình trên.

```bash
ssh-keygen -t ed25519 -f "$JETSON_SSH_KEY" -C mecanum-laptop
ssh-copy-id -i "${JETSON_SSH_KEY}.pub" "$JETSON_SSH_HOST"
```

`ssh-copy-id` sẽ hỏi mật khẩu tài khoản Jetson. Nếu đặt passphrase cho key, nạp key vào SSH agent trong phiên desktop đang dùng.

```bash
eval "$(ssh-agent -s)"
ssh-add "$JETSON_SSH_KEY"
ssh -i "$JETSON_SSH_KEY" -o BatchMode=yes "$JETSON_SSH_HOST" hostname
```

Kết quả phải in hostname Jetson mà không hỏi mật khẩu. Mọi script RViz và điều khiển đều cần bước này hoạt động. Máy mới có thể tạo key riêng, đăng ký public key với Jetson và dùng tên key do bạn chọn trong `JETSON_SSH_KEY`.

Mỗi terminal laptop dùng điều khiển xe cần nạp lại cấu hình.

```bash
source ~/.config/mecanum/jetson.env
```

Khi đổi Wi-Fi hoặc IP, sửa `JETSON_SSH_HOST` trong file trên rồi nạp lại. Trong một phiên terminal khác, SSH vào **Jetson** khi cần thao tác trực tiếp.

```bash
ssh -i "$JETSON_SSH_KEY" "$JETSON_SSH_HOST"
```

## 3. Kiểm tra xe từ máy mới

Chạy trong terminal **Jetson**.

```bash
docker ps -a --format '{{.Names}}  {{.Status}}'
docker image ls
ls -l /dev/serial/by-path/
test -d ~/lidar_test && test -d ~/mecanum_ros2_usb && echo 'Thu muc xe OK'
```

Xe đang triển khai cần có container `lidar-ros`, image `jetson-ros2:humble`, thư mục `~/lidar_test` và `~/mecanum_ros2_usb`. Tài khoản SSH phải chạy được `docker` trực tiếp vì script từ laptop gọi Docker qua SSH. Nếu báo permission denied ở Docker socket, quản trị viên Jetson có thể thêm tài khoản vào nhóm `docker`, rồi bạn thoát SSH và kết nối lại.

```bash
sudo usermod -aG docker "$USER"
```

Nhóm `docker` có quyền quản trị máy qua Docker. Chỉ thực hiện cho tài khoản được phép quản lý xe.

Với cách đấu USB hiện tại, các đường dẫn mặc định là như sau.

| Thiết bị | Đường dẫn trên Jetson |
|---|---|
| LiDAR | `/dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0` |
| ESP32 | `/dev/serial/by-path/platform-70090000.xusb-usb-0:3.2:1.0-port0` |

LiDAR được ánh xạ thành `/dev/rplidar` trong container `lidar-ros`. Script `~/mecanum_ros2_usb/run_gamepad_host.sh` ánh xạ ESP32 thành `/dev/ttyUSB0` trong container động cơ. Nếu đổi vị trí cắm USB, kiểm tra lại hai đường dẫn và hướng dẫn cấu hình ở README trước khi chạy.

Đổi laptop vẫn sử dụng các tệp đã triển khai trên cùng Jetson. Nếu cập nhật phần mềm của xe, cần cập nhật cả mã laptop và mã Jetson theo README. Đặc biệt, nút chạy từ RViz cần `follow_selected.py` trên Jetson hỗ trợ `--rviz-control`. Có thể kiểm tra mà không mở cổng động cơ bằng lệnh sau trên **Jetson**.

```bash
docker start lidar-ros
docker exec lidar-ros bash -c \
  'source /opt/ros/humble/setup.bash && python3 /results/follow_selected.py --help'
```

## 4. Kết nối tay cầm để lái quét bản đồ

Ghép tay cầm với **laptop**, qua USB hoặc Bluetooth trong phần Settings của Linux. Kiểm tra trên laptop.

```bash
ls -l /dev/input/js*
jstest /dev/input/js0
```

Nhấn L1 và di chuyển cần để xác nhận có tín hiệu, sau đó Ctrl+C để thoát `jstest`. Mã hiện tại dùng tay cầm có mã nút L1 Linux `310`, các trục tiến/ngang/xoay tương ứng mã `1`, `0`, `3`. Tay cầm có cách ánh xạ khác cần chỉnh `laptop/gamepad_drive.py`.

Nếu user chưa có quyền đọc thiết bị tay cầm, có thể thêm user vào nhóm `input`, đăng xuất desktop rồi đăng nhập lại.

```bash
sudo usermod -aG input "$USER"
```

Nhóm này cho phép đọc thiết bị đầu vào của máy. Có thể dùng quy tắc udev cấp quyền riêng cho tay cầm theo chính sách của máy.

Để chỉ kiểm tra nhận nút và cần từ repo, chạy trên **laptop** khi các phiên điều khiển khác đã dừng.

```bash
cd ~/Mecanum_robot
source ~/.config/mecanum/jetson.env
python3 laptop/gamepad_drive.py
```

Chế độ mặc định khóa chuyển động. Kiểm tra `L1_vat_ly`, `san_sang`, rồi Ctrl+C. Khi lái quét, cần thả L1 một lần với hai cần ở giữa để mở điều kiện bắt đầu, sau đó giữ L1 để lái.

## 5. Build giao diện RViz trên laptop

```bash
cd ~/Mecanum_robot
source /opt/ros/jazzy/setup.bash
panel_dir="$HOME/.local/share/mecanum_mapping_panel"
colcon --log-base "$panel_dir/log" build --base-paths laptop/rviz_mapping_panel \
  --build-base "$panel_dir/build" --install-base "$panel_dir/install"
source "$panel_dir/install/setup.bash"
ros2 pkg prefix mecanum_mapping_panel
```

Build thành công sẽ có một package `mecanum_mapping_panel`. Sau khi cập nhật mã C++ của bảng RViz, build lại và mở lại RViz.

```bash
source ~/.config/mecanum/jetson.env
bash laptop/view_map.sh --mapping-panel
```

RViz phải có bảng **Quét bản đồ** với các nút **Tạo bản đồ mới**, **Bật tay cầm**, **Lưu bản đồ**, **Kết thúc phiên quét**, **Bắt đầu chạy tuyến** và **Dừng xe**. Nếu bảng bị ẩn, bật lại từ menu **Panels**.

Script đã thiết lập ROS domain riêng trên laptop và truyền dữ liệu bằng SSH giữa Jazzy và Humble. Chạy đúng script để dùng môi trường này.

## 6. Quét và lưu bản đồ ở nơi mới

Đặt xe tại một vị trí dễ xác định và ghi nhớ vị trí, hướng đầu xe ban đầu. Đây là mốc gốc của bản đồ mới. Bật nguồn LiDAR, ESP32 và động cơ trước khi lái.

1. Bấm **Dừng xe** nếu đang chạy tuyến. Kết thúc mọi chương trình lái bằng terminal.
2. Trên **Jetson**, chạy `docker restart lidar-ros` để kết thúc phiên LiDAR, SLAM hoặc Nav2 cũ. RViz sẽ tự nối lại luồng dữ liệu.
3. Trên RViz, bấm **Tạo bản đồ mới** và đợi thông báo có bản đồ mới.
4. Bấm **Bật tay cầm**. Hai cần để giữa, thả L1 một lần rồi giữ L1 để lái. Thả L1 để dừng xe.
5. Lái chậm qua các khu vực cần chạy Nav2, tránh xoay gấp. Quay lại vùng đã quét và kiểm tra tường, góc phòng có khớp nhau trên map.
6. Đưa xe về vị trí và hướng ban đầu nếu muốn dùng tư thế AMCL mặc định `(0, 0, 0)`. Chỉ thực hiện khi đường về thông thoáng.
7. Thả L1, đợi xe đứng yên, bấm **Tắt tay cầm** rồi bấm **Lưu bản đồ**.
8. Đợi trạng thái **Đã lưu** hiển thị đường dẫn file. Mỗi lần lưu tạo một thư mục mới với `map.yaml` và `map.pgm` trên Jetson, trong `~/lidar_test/rviz_maps/`.
9. Bấm **Kết thúc phiên quét**. Nếu phiên này đã lưu thành công, phần mềm chọn map mới trong `nav2_plan.yaml`, dừng SLAM và khởi động Nav2.
10. Đợi map, vị trí xe và vùng vật cản hiện ổn định. Xác nhận vị trí và hướng xe trước khi chọn đích.

Lưu map mới trong phiên đang quét, sau đó bấm Kết thúc phiên quét để chuyển sang điều hướng. Đóng cửa sổ RViz kết thúc phiên quét, còn thao tác Kết thúc phiên quét thực hiện thêm bước mở Nav2 sau một lần lưu thành công.

## 7. Xác nhận vị trí ban đầu của AMCL

Map được lưu tự động, còn tư thế khởi tạo AMCL cần đúng với vị trí xe thật. File `~/lidar_test/nav2_plan.yaml` trên Jetson chứa `amcl.ros__parameters.initial_pose`. Mặc định của xe là `(x=0, y=0, yaw=0)` trong hệ map.

Nếu đã đặt xe đúng mốc và hướng lúc bắt đầu quét, có thể dùng giá trị này. Nếu xe đang ở nơi khác, xác định tọa độ và hướng tương ứng trên map rồi cập nhật tư thế. Công cụ **2D Goal Pose** đặt đích, không thực hiện việc đặt tư thế AMCL.

Ví dụ dưới đây chạy trên **Jetson** khi AMCL đang hoạt động. Thay ba số sau `pose` bằng `x` mét, `y` mét và yaw độ đo từ trục `+x` của map, chiều dương ngược kim đồng hồ. Ví dụ `0.0 0.0 0.0` chỉ đúng khi xe ở mốc gốc và đúng hướng gốc.

```bash
docker exec -i -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros \
  bash -c 'source /opt/ros/humble/setup.bash && python3 - "$@"' pose 0.0 0.0 0.0 <<'PY'
import math
import sys
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

x, y, yaw_deg = map(float, sys.argv[1:])
rclpy.init()
node = rclpy.create_node('set_robot_initial_pose')
publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
message = PoseWithCovarianceStamped()
message.header.frame_id = 'map'
message.pose.pose.position.x = x
message.pose.pose.position.y = y
angle = math.radians(yaw_deg)
message.pose.pose.orientation.z = math.sin(angle / 2)
message.pose.pose.orientation.w = math.cos(angle / 2)
message.pose.covariance[0] = 0.25
message.pose.covariance[7] = 0.25
message.pose.covariance[35] = math.radians(15) ** 2
try:
    deadline = time.monotonic() + 5
    while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if publisher.get_subscription_count() == 0:
        raise RuntimeError('AMCL chưa nhận /initialpose. Kiểm tra phiên Nav2.')
    message.header.stamp = node.get_clock().now().to_msg()
    publisher.publish(message)
    rclpy.spin_once(node, timeout_sec=0.5)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

Quan sát RViz và đối chiếu hướng đầu xe, vị trí tương đối với tường và đồ vật. Nếu chưa xác định đúng vị trí, đặt lại tư thế trước khi chạy tuyến.

## 8. Chọn đích và chạy bằng nút RViz

1. Đặt **Fixed Frame** là `map`.
2. Chọn công cụ **2D Goal Pose** trên thanh công cụ. Nhấn tại đích rồi kéo mũi tên theo hướng đầu xe cần quay tới, sau đó thả chuột.
3. Đợi đường Nav2 xuất hiện. Terminal mở RViz sẽ in **Đã lập và lưu đường** cùng chiều dài tuyến.
4. Kiểm tra đường đi trên map và vùng sàn thực tế, sau đó bấm **Bắt đầu chạy tuyến** trong bảng Quét bản đồ.
5. Bấm **Dừng xe** khi muốn kết thúc sớm. Sau khi tới đích, mỗi lượt mới cần chọn lại tuyến và bấm Bắt đầu.

Lượt chạy bằng nút RViz dùng tín hiệu giữ chạy từ bảng điều khiển, nên bạn có thể vận hành mà không cầm L1. Đóng RViz hoặc mất tín hiệu sẽ kết thúc lượt. Tầng điều khiển vẫn kiểm tra dữ liệu LiDAR, odometry và vật cản gần xe. Xe dùng động cơ không có encoder nên sai số vị trí, hướng và quãng dừng cần được đánh giá trên sàn thực tế.

Nếu muốn dùng cách giữ L1, mở một terminal khác trên **laptop** và chạy lệnh dưới đây sau khi đã chọn tuyến. Kết thúc lượt điều khiển bằng nút RViz trước khi dùng lệnh này.

```bash
cd ~/Mecanum_robot
source ~/.config/mecanum/jetson.env
bash laptop/run_selected_follow.sh
```

Chế độ thử đi vòng rồi nhập lại tuyến tham chiếu dùng `bash laptop/run_selected_follow.sh --detour` và giữ L1. Nút Bắt đầu trên RViz sử dụng chế độ Nav2 lập lại đường tới đích.

## 9. Dùng lại map đã lưu sau khi bật lại xe

Trên **Jetson**, kiểm tra `yaml_filename` đang trỏ đến map muốn dùng.

```bash
head -n 4 ~/lidar_test/nav2_plan.yaml
ls ~/lidar_test/rviz_maps/
```

Map path trong container bắt đầu bằng `/results/`, tương ứng `~/lidar_test/` trên Jetson. Ví dụ `/results/rviz_maps/map_20261208_152618_608906/map.yaml`.

Kết thúc lượt điều khiển cũ, rồi trên **Jetson**, mở terminal thứ nhất.

```bash
docker restart lidar-ros
bash ~/lidar_test/run_nav2_plan.sh
```

Giữ terminal này mở. Mở SSH thứ hai vào **Jetson** và chạy controller cùng navigator.

```bash
docker exec -it -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 launch /results/nav2_follow.launch.py'
```

Trên **laptop**, mở RViz như mục 5, kiểm tra vị trí AMCL theo mục 7, rồi chọn đích và chạy theo mục 8. Khi chỉ dùng lại map, có thể để các nút quét bản đồ ở trạng thái chờ.

## 10. Tìm kết quả và sao chép về laptop

Các đường dẫn dưới đây nằm trên **Jetson**.

| Dữ liệu | Đường dẫn |
|---|---|
| Map mỗi lần lưu | `~/lidar_test/rviz_maps/map_<thời điểm>/map.yaml` và `map.pgm` |
| Tư thế đầu, lúc dừng, sau dừng 2 giây | `~/lidar_test/nav2_trials/*.csv` |
| Log planner sau khi chuyển từ bảng quét | `~/lidar_test/logs/nav2_plan_rviz.log` |
| Log controller và navigator | `~/lidar_test/logs/nav2_follow_rviz.log` |

Các lượt Nav2 mặc định ghi tư thế và log sự kiện. Muốn phân tích toàn bộ quỹ đạo, cần ghi thêm ROS bag hoặc CSV liên tục trong lúc chạy.

Chép kết quả bằng lệnh trên **laptop**.

```bash
source ~/.config/mecanum/jetson.env
result_dir="$HOME/Downloads/Nav2_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$result_dir"
scp -r -i "$JETSON_SSH_KEY" "$JETSON_SSH_HOST:lidar_test/nav2_trials" "$result_dir/"
scp -i "$JETSON_SSH_KEY" "$JETSON_SSH_HOST:lidar_test/logs/nav2_plan_rviz.log" \
  "$JETSON_SSH_HOST:lidar_test/logs/nav2_follow_rviz.log" "$result_dir/"
```

## 11. Xử lý lỗi thường gặp

| Hiện tượng | Cách kiểm tra và xử lý |
|---|---|
| SSH hỏi mật khẩu hoặc báo `Permission denied` | Nạp `jetson.env`, kiểm tra IP, public key trên Jetson và `ssh-add`, sau đó thử SSH với `BatchMode=yes`. |
| Docker socket permission denied | Kiểm tra quyền Docker của user SSH trên Jetson, kết nối lại sau khi đổi nhóm. |
| Chưa nhận LiDAR hoặc cổng đã đổi | Kiểm tra nguồn, cáp và `ls -l /dev/serial/by-path/` trên Jetson, đối chiếu ánh xạ `/dev/rplidar`. |
| RViz thiếu bảng Quét bản đồ | Build package rồi mở bằng `bash laptop/view_map.sh --mapping-panel`, kiểm tra menu Panels. |
| Không có map sau khi restart container | Giữ RViz mở để relay nối lại, kiểm tra phiên SLAM hoặc Nav2 đã chạy trên Jetson. |
| Báo đang có SLAM hoặc Nav2 khi tạo map mới | Dừng lượt chạy và tay cầm, chạy `docker restart lidar-ros`, rồi bấm Tạo bản đồ mới. |
| Quét xong chọn đích nhưng không có đường | Lưu map, bấm Kết thúc phiên quét và đợi Nav2 chạy. Kiểm tra đích trong phần đã quét và vị trí AMCL. |
| Bắt đầu không chạy | Xem thông báo trong bảng và tooltip, kiểm tra đã có tuyến hợp lệ, Nav2 sẵn sàng và không có phiên tay cầm khác giữ cổng. |
| Thông báo xe cách đầu đường hơn 20 cm | Chọn lại đích để lập tuyến từ vị trí hiện tại. |
| Chạy bằng L1 nhưng không di chuyển | Thả L1 một lần khi cả hai cần ở giữa, rồi giữ lại. Kiểm tra LiDAR, odometry, nguồn động cơ và vật cản gần. |
| Vị trí hoặc hướng xe trên map sai | Đặt lại tư thế AMCL theo mục 7 trước khi chạy. |
| Thông báo cần khởi động lại action server | Kết thúc lượt, restart container rồi mở lại hai phiên Nav2 theo mục 9. |

## 12. Cập nhật mã trên laptop

Trong repo laptop, xem thay đổi cục bộ trước khi cập nhật. Giữ cấu hình IP và key trong `~/.config/mecanum/jetson.env` để dùng lại sau khi lấy mã mới.

```bash
cd ~/Mecanum_robot
git status
git pull --ff-only
```

Build lại bảng RViz theo mục 5 rồi đóng và mở lại RViz. Những bản cập nhật thay đổi mã Jetson cần được triển khai đồng thời trên xe theo README.
