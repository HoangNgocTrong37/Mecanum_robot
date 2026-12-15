# Xe mecanum điều khiển bằng Jetson Nano và ESP32

Xe dùng Jetson Nano 2 GB, ESP32 nối USB, hai driver TB6612FNG và RPLIDAR A1. Jetson chạy ROS 2 Humble trong Docker. Laptop chạy RViz trên ROS 2 Jazzy và gửi thao tác tay cầm qua SSH.

## Đọc mã nguồn

| Nơi chạy | Mã nguồn |
|---|---|
| ESP32 | [esp32/esp32_mecanum_serial/](esp32/esp32_mecanum_serial/) (firmware V2 PWM) và [esp32/esp32_mecanum_v3/](esp32/esp32_mecanum_v3/) (**firmware V3 `MECANUM_TWIST_V3`** có vòng kín PI MPU6500/6050 + đo dòng/chốt quá dòng INA219 + GPIO5 FR PWM). |
| Jetson Nano | [jetson/motor/](jetson/motor/) chứa cầu nối V2/V3 (`mecanum_bridge.py`, `control_core.py`, `gamepad_receiver.py`, `keyboard_drive.py`). [jetson/navigation/](jetson/navigation/) chứa Docker, LiDAR, RF2O, SLAM, Nav2 và [jetson/navigation/nav2_exp/](jetson/navigation/nav2_exp/) (stack thực nghiệm Nav2 TN1–TN5 kèm cầu nối an toàn `/scan` + `TF`). |
| Laptop | [laptop/](laptop/) chứa trình đọc tay cầm, cấu hình RViz và các lệnh gửi yêu cầu qua SSH. |
| Thực nghiệm & Phân tích | [experiments/](experiments/) chứa toàn bộ mã chạy thí nghiệm, script phân tích, báo cáo, dump tham số và hình vẽ cho **ESP32 V3 (TN3–TN5)**, **M01/M02 (SLAM & AMCL)** và **Nav2 (TN1–TN5)**. |

[Sơ đồ đấu dây và giao thức USB](jetson/motor/README_VI.md)

RPLIDAR phát `/scan`. RF2O so khớp các lượt quét và phát `/odom_lidar` cùng TF `odom → base_link`. AMCL định vị xe trên bản đồ và phát TF `map → odom`. Nav2 dùng dữ liệu đó để bám tuyến. Bridge quy đổi lệnh thân xe thành PWM. Tốc độ từng bánh vẫn là vòng hở vì xe không có encoder.

Mã RF2O dựa trên [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/b38c68e46387b98845ecbfeb6660292f967a00d3), có chỉnh sửa để xuất vận tốc dọc, ngang và xoay trong hệ tọa độ thân xe. [Giấy phép RF2O](jetson/navigation/rf2o_laser_odometry/LICENSE)

## Tái tạo trên xe khác

### 1. ESP32 và cơ khí

Nạp [firmware ESP32](esp32/esp32_mecanum_serial/esp32_mecanum_serial.ino) bằng Arduino IDE với board **ESP32 Dev Module**, core ESP32 3.x. Đấu dây theo bảng GPIO trong hướng dẫn phần động cơ.

Đo lại bán kính bánh và nửa khoảng cách giữa các trục bánh. Xe gốc dùng `wheel_radius=0.047`, `lx=0.092`, `ly=0.1375` (m) và `pwm_per_rad_s=9.55` làm giá trị khởi đầu. Cập nhật chúng trong `keyboard_drive.py` và `gamepad_receiver.py`. Kiểm tra chiều lăn cùng dấu điều khiển khi kê bánh. Sửa vị trí và góc lắp LiDAR trong `rf2o_bringup.launch.py` và phần kiểm tra vật cản của `gamepad_receiver.py`. Cập nhật bán kính bao trong YAML lập đường và footprint trong YAML điều khiển. Xe gốc dài 0,28 m, rộng 0,32 m, với LiDAR tiến 0,06 m, cao 0,165 m và yaw 180°.

### 2. Jetson

Trong thư mục repo trên Jetson, chép mã từ `jetson/` vào hai thư mục triển khai `~/mecanum_ros2_usb` và `~/lidar_test`, rồi build image. Tài khoản trên Jetson cần chạy được Docker.

```bash
mkdir -p ~/mecanum_ros2_usb ~/lidar_test/rf2o_ws/src
cp -r jetson/motor/. ~/mecanum_ros2_usb/
cp jetson/navigation/*.launch.py jetson/navigation/*.yaml jetson/navigation/run_{rf2o,slam,localization,nav2_plan}.sh jetson/navigation/follow_selected.py jetson/navigation/replan_to_pose.xml jetson/navigation/route_{supervisor,execution,geometry}.py ~/lidar_test/
cp jetson/motor/fastdds_udp.xml ~/lidar_test/
cp -r jetson/navigation/rf2o_laser_odometry ~/lidar_test/rf2o_ws/src/

docker build --build-arg ROBOT_UID="$(id -u)" --build-arg ROBOT_GID="$(id -g)" \
  -t jetson-ros2:humble jetson/navigation
```

Xác định cổng bằng `ls -l /dev/serial/by-path/`. Gán `LIDAR_DEVICE` theo cổng LiDAR. Cập nhật giá trị mặc định của `ESP32_DEVICE` trong `~/mecanum_ros2_usb/run_gamepad_host.sh` nếu cổng ESP32 khác, để cả lệnh từ SSH dùng đúng cổng.

```bash
export LIDAR_DEVICE=/dev/serial/by-path/THAY_BANG_CONG_LIDAR
lidar_port=$(readlink -e "$LIDAR_DEVICE")
docker create --name lidar-ros --network host \
  --device "$lidar_port:/dev/rplidar" --group-add "$(stat -c %g "$lidar_port")" \
  -v "$HOME/lidar_test:/results" jetson-ros2:humble
docker start lidar-ros
docker exec lidar-ros bash -c '
  source /opt/ros/humble/setup.bash
  cd /results/rf2o_ws
  colcon build --executor sequential
'
```

Mở `bash ~/lidar_test/run_slam.sh` và lái xe theo mục 3 để quét bản đồ. Khi quét xong, lưu bản đồ từ một terminal Jetson khác trong lúc SLAM còn chạy.

```bash
docker exec -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 run nav2_map_server map_saver_cli -f /results/map'
```

Nếu dùng chế độ định vị bằng SLAM Toolbox, lưu thêm pose graph khi node lập bản đồ còn chạy.

```bash
docker exec -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: /results/map}"'
```

Dừng SLAM, đặt `yaml_filename` trong `~/lidar_test/nav2_plan.yaml` thành `/results/map.yaml` và chỉnh `initial_pose` theo vị trí đặt xe trên bản đồ. Mở `bash ~/lidar_test/run_nav2_plan.sh` với biến `LIDAR_DEVICE` đã đặt. Để định vị bằng SLAM Toolbox, đặt `map_file_name: /results/map` và `map_start_pose` trong `slam_localization_mecanum.yaml`, rồi chạy `bash ~/lidar_test/run_localization.sh` thay cho `run_nav2_plan.sh`.

### 3. Laptop và chạy tuyến

Clone cả repo trên laptop đã có ROS 2 Jazzy và RViz, rồi chạy các lệnh dưới đây từ thư mục gốc của repo. Relay chạy trong container Jetson qua SSH. Dùng **2D Goal Pose** trong RViz với Fixed Frame là `map`. Nhấn ở đích rồi kéo mũi tên theo hướng đầu xe cần quay tới.

```bash
export JETSON_SSH_HOST=ten_dang_nhap@dia_chi_jetson
export JETSON_SSH_KEY="$HOME/.ssh/ten_khoa_rieng"
bash laptop/view_map.sh
```

Để lái tay, ghép tay cầm với laptop và chạy `python3 laptop/gamepad_drive.py --drive`. Để lái bằng bàn phím, chạy `bash ~/mecanum_ros2_usb/run_keyboard.sh` trong SSH. Chỉ dùng một chế độ điều khiển tại một thời điểm.

Để bám tuyến đã chọn, mở controller trong một terminal Jetson:

```bash
docker exec -it -e FASTRTPS_DEFAULT_PROFILES_FILE=/results/fastdds_udp.xml lidar-ros \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 launch /results/nav2_follow.launch.py'
```

Sau khi chọn đích trong RViz, đợi terminal mở RViz in **Đã lập và lưu đường** và xem chiều dài tuyến. Trong một terminal khác trên laptop, nạp lại hai biến SSH ở trên rồi chạy:

```bash
bash laptop/run_selected_follow.sh
```

Lệnh kiểm tra tuyến trước khi mở cổng ESP32. Xe có thể chạy tuyến do Nav2 lập trong vùng bản đồ khả dụng. Để cần analog ở giữa. Giữ L1 để cho phép chạy tới vị trí và hướng đã chọn, thả L1 để dừng. Trong khi chạy, Nav2 lập lại đường mỗi giây theo costmap và cập nhật đường trên RViz. Nếu lập đường hoặc điều khiển thất bại, Nav2 dừng và thử lại tối đa hai lần. Nếu vật cản chặn hết các lối đi, lượt chạy kết thúc.

Mỗi lượt đã nhận đích lưu CSV trong `~/lidar_test/nav2_trials/` trên Jetson. File ghi tư thế lúc bắt đầu, lúc lượt kết thúc và sau khi đã gửi lệnh dừng 2 giây. Cột `outcome` cho biết lượt tới đích, bị hủy hay Nav2 báo lỗi.

### 4. Quét bản đồ từ RViz

Build bảng **Quét bản đồ** một lần trên laptop có ROS 2 Jazzy, Qt5 và colcon.

```bash
source /opt/ros/jazzy/setup.bash
panel_dir="$HOME/.local/share/mecanum_mapping_panel"
colcon --log-base "$panel_dir/log" build --base-paths laptop/rviz_mapping_panel \
  --build-base "$panel_dir/build" --install-base "$panel_dir/install"
bash laptop/view_map.sh --mapping-panel
```

Kết nối LiDAR và dừng phiên SLAM hoặc Nav2 cũ trước khi bấm **Tạo bản đồ mới**. Nếu Nav2 đang chạy nền, kết thúc lượt bám tuyến rồi chạy `docker restart lidar-ros` trên Jetson để đưa container về trạng thái rảnh. Sau khi có bản đồ, bật tay cầm và giữ L1 để lái. Tắt tay cầm trước khi bấm **Lưu bản đồ**. Mỗi lần lưu tạo `map.yaml` và `map.pgm` trong một thư mục riêng dưới `~/lidar_test/rviz_maps/`. Bấm **Kết thúc phiên quét** trước khi chuyển về Nav2. Sau khi lưu thành công, bản đồ mới được chọn trong `nav2_plan.yaml`. Sau khi lưu, bấm **Kết thúc phiên quét** để dừng SLAM và khởi động Nav2 với bản đồ vừa chọn. Đợi Nav2 sẵn sàng rồi chọn **2D Goal Pose**.

### 5. Thử đi vòng rồi nhập lại tuyến gốc

Chế độ thử dưới đây giữ tuyến RViz làm tham chiếu. Khi gặp vật cản, xe dừng và bộ giám sát tìm mốc nhập lại phía sau đoạn bị chắn. Mỗi lượt chỉ dùng một chế độ bám tuyến.

```bash
bash laptop/run_selected_follow.sh --detour
```

Giữ L1 để cho phép chạy. Chế độ này áp dụng giới hạn PWM và vùng dừng gần xe. Có thể xem đường đang chạy trên Jetson ở `/route_supervisor/active_path`. Chạy kiểm tra logic đi vòng trên laptop bằng `PYTHONPATH=jetson/navigation python3 -m unittest discover -s jetson/navigation/tests`.

### 6. Firmware V3, cầu nối an toàn và bộ thí nghiệm TN1–TN5 / M01–M02

- **Firmware V3 vận hành thực tế:** [esp32/esp32_mecanum_v3/esp32_mecanum_v3.ino](esp32/esp32_mecanum_v3/esp32_mecanum_v3.ino) (xem [hướng dẫn biên dịch và tham số V3](esp32/esp32_mecanum_v3/README.md)).
- **Stack thực nghiệm Nav2 TN1–TN5 + cầu nối an toàn:** [jetson/navigation/nav2_exp/](jetson/navigation/nav2_exp/) (`nav2_exp.launch.py`, `nav2_exp.yaml`, `nav2_safety_bridge.py`, `scan_gate.py`, `nav2_exp_runner.py`, `param_dumps/`).
- **Toàn bộ mã chạy, script phân tích, báo cáo và đồ thị thực nghiệm:** xem mục lục tại [experiments/README.md](experiments/README.md).
