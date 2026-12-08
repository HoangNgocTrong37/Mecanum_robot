# Xe mecanum điều khiển bằng Jetson Nano và ESP32

Xe dùng Jetson Nano 2 GB, ESP32 nối USB, hai driver TB6612FNG và RPLIDAR A1. Jetson chạy ROS 2 Humble trong Docker. Laptop chạy RViz trên ROS 2 Jazzy và gửi thao tác tay cầm qua SSH.

## Đọc mã nguồn

| Nơi chạy | Mã nguồn |
|---|---|
| ESP32 | [esp32/](esp32/) chứa một tệp firmware `esp32_mecanum_serial.ino`. |
| Jetson Nano | [jetson/motor/](jetson/motor/) chứa cầu nối Twist–PWM và phần nhận lệnh điều khiển. [jetson/navigation/](jetson/navigation/) chứa Docker, LiDAR, RF2O, SLAM và Nav2. |
| Laptop | [laptop/](laptop/) chứa trình đọc tay cầm, cấu hình RViz và các lệnh gửi yêu cầu qua SSH. |

[Sơ đồ đấu dây và giao thức USB](jetson/motor/README_VI.md)

RPLIDAR phát `/scan`. RF2O so khớp các lượt quét và phát `/odom_lidar` cùng TF `odom → base_link`. AMCL định vị xe trên bản đồ và phát TF `map → odom`. Nav2 dùng dữ liệu đó để bám tuyến. Bridge quy đổi lệnh thân xe thành PWM. Tốc độ từng bánh vẫn là vòng hở vì xe không có encoder.

Mã RF2O dựa trên [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/b38c68e46387b98845ecbfeb6660292f967a00d3), có chỉnh sửa để xuất vận tốc dọc, ngang và xoay trong hệ tọa độ thân xe. [Giấy phép RF2O](jetson/navigation/rf2o_laser_odometry/LICENSE)

## Tái tạo trên xe khác

### 1. ESP32 và cơ khí

Nạp [firmware ESP32](esp32/esp32_mecanum_serial/esp32_mecanum_serial.ino) bằng Arduino IDE với board **ESP32 Dev Module**, core ESP32 3.x. Đấu dây theo bảng GPIO trong hướng dẫn phần động cơ.

Đo lại bán kính bánh và nửa khoảng cách giữa các trục bánh. Xe gốc dùng `wheel_radius=0.047`, `lx=0.092`, `ly=0.1375` (m) và `pwm_per_rad_s=9.55` làm giá trị khởi đầu. Cập nhật chúng trong `keyboard_drive.py` và `gamepad_receiver.py`. Kiểm tra chiều lăn cùng dấu điều khiển khi kê bánh. Sửa vị trí và góc lắp LiDAR trong `rf2o_bringup.launch.py` và phần kiểm tra vật cản của `gamepad_receiver.py`. Cập nhật footprint trong cả hai YAML Nav2. Xe gốc dài 0,28 m, rộng 0,32 m, với LiDAR tiến 0,06 m, cao 0,165 m và yaw 180°.

### 2. Jetson

Trong thư mục repo trên Jetson, chép mã từ `jetson/` vào hai thư mục triển khai `~/mecanum_ros2_usb` và `~/lidar_test`, rồi build image. Tài khoản trên Jetson cần chạy được Docker.

```bash
mkdir -p ~/mecanum_ros2_usb ~/lidar_test/rf2o_ws/src
cp -r jetson/motor/. ~/mecanum_ros2_usb/
cp jetson/navigation/*.launch.py jetson/navigation/*.yaml jetson/navigation/run_{rf2o,slam,localization,nav2_plan}.sh jetson/navigation/follow_selected.py ~/lidar_test/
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

### 2.1. Lập bản đồ bằng bảng điều khiển RViz

Bảng **Quét bản đồ** chạy trong RViz Jazzy trên laptop. Jetson vẫn chạy
SLAM Toolbox Humble. Cần thiết lập Jetson như mục 1–2 và giữ container
`lidar-ros` đang chạy ở trạng thái rảnh. Dừng các phiên SLAM, RF2O hoặc Nav2
mở bằng terminal trước khi tạo bản đồ từ panel.

Build plugin một lần trên laptop, từ gốc repo (cần Qt5 development, ROS 2
Jazzy có RViz và colcon):

```bash
source /opt/ros/jazzy/setup.bash
panel_dir="$HOME/.local/share/mecanum_mapping_panel"
colcon --log-base "$panel_dir/log" build --base-paths laptop/rviz_mapping_panel \
  --build-base "$panel_dir/build" --install-base "$panel_dir/install"
bash laptop/view_map.sh --mapping-panel
```

1. Bấm **Tạo bản đồ mới**, chờ trạng thái báo nhận bản đồ.
2. Bấm **Bật tay cầm**. Nhả L1 một lần khi hai cần ở giữa, sau đó giữ L1 để
   lái quét; thả L1 để dừng.
3. Khi xe dừng, bấm **Tắt tay cầm**, rồi bấm **Lưu bản đồ**.
   Mỗi lần lưu thành công tạo cặp `map.yaml` và `map.pgm` trên Jetson, trong
   `~/lidar_test/rviz_maps/map_<thời điểm>/`. Panel hiển thị đường dẫn YAML
   trong container (`/results/...`). Không ghi đè bản đồ cũ.
4. Bấm **Kết thúc phiên quét** trước khi tạo một bản đồ mới hoặc chuyển sang
   điều hướng. Để dùng bản đồ mới với AMCL, đặt `yaml_filename` vào đúng tệp
   vừa lưu như mục 2. Panel chưa lưu pose graph để chỉnh sửa hoặc quét tiếp
   một bản đồ SLAM Toolbox đã lưu.

Panel quản lý riêng phiên SLAM nó tạo và giữ luồng điều khiển tay cầm hiện
có. Lệnh `bash laptop/view_map.sh` không có tham số vẫn mở RViz theo cách cũ.

### 3. Laptop và chạy tuyến

Clone cả repo trên laptop đã có ROS 2 Jazzy và RViz, rồi chạy các lệnh dưới đây từ thư mục gốc của repo. Relay gửi `jetson/navigation/stream_map.py` qua SSH để chạy trong container trên Jetson. Trong RViz (Fixed Frame: `map`), chọn **2D Goal Pose**. Nhấn tại vị trí đích, kéo mũi tên theo hướng đầu xe cần quay tới, rồi thả chuột. Thao tác này chỉ lập và hiển thị đường.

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

Trong terminal laptop khác, nạp lại hai biến SSH ở trên. Khi RViz đã vẽ tuyến, lưu tuyến hiện tại và chuyển lên Jetson:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE
route_dir=$(mktemp -d)
ros2 topic echo /plan nav_msgs/msg/Path --qos-durability transient_local --once --timeout 5 > "$route_dir/path.yaml"
python3 - "$route_dir" <<'PY'
import json
import math
import sys
from pathlib import Path

import yaml

directory = Path(sys.argv[1])
path = next(yaml.safe_load_all((directory / 'path.yaml').read_text()))
if not path or path.get('header', {}).get('frame_id') != 'map' or len(path['poses']) < 2:
    raise SystemExit('Chưa có tuyến hợp lệ trong RViz.')
points = []
for entry in path['poses']:
    p = entry['pose']['position']
    q = entry['pose']['orientation']
    yaw = math.atan2(2 * (q['w']*q['z'] + q['x']*q['y']),
                     1 - 2 * (q['y']**2 + q['z']**2))
    points.append([p['x'], p['y'], yaw])
(directory / 'selected_follow_path.json').write_text(json.dumps(points))
PY
test -s "$route_dir/selected_follow_path.json" &&
  scp -i "$JETSON_SSH_KEY" "$route_dir/selected_follow_path.json" "$JETSON_SSH_HOST:lidar_test/"
```

Chạy `bash laptop/run_selected_follow.sh` từ repo trên laptop. Để hai cần analog ở giữa, giữ L1 để bám tuyến và thả L1 để dừng. Xe bám tuyến và quay tới hướng mũi tên ở đích; dung sai hướng cấu hình là 0,25 rad (khoảng 14°). Bản đồ phòng và tuyến là dữ liệu tạo riêng cho từng xe và môi trường.

### 4. Thử đi vòng rồi nhập lại tuyến

Bản thử dùng một tuyến RViz đã lưu như mục 3. Giữ nguyên tuyến tham chiếu trong
suốt lượt thử. Khi có vật cản, `route_supervisor.py` dừng lệnh, hủy
`FollowPath`, chờ kết quả cuối và xác nhận xe đã đứng yên bằng `/odom_lidar`.
Từ vị trí dừng, nó gọi `ComputePathToPose` cho các điểm nhập phía sau đoạn bị
chắn. Sau khi bám đường vòng, node kiểm tra sai số vị trí, hướng và đoạn phía
trước rồi mới gửi phần tuyến gốc còn lại cho controller. Nếu không thể tiếp
tục trong giới hạn đặt trước, node báo `LOCKED`. Không gọi điều hướng thẳng
tới đích thay cho bước nhập tuyến.

Cập nhật các tệp chạy trên Jetson từ thư mục repo rồi khởi động lại phiên
planner/controller ở mục 3:

```bash
cp jetson/navigation/route_{supervisor,execution,geometry}.py jetson/navigation/nav2_plan.yaml ~/lidar_test/
cp jetson/motor/gamepad_receiver.py ~/mecanum_ros2_usb/
```

Trên laptop, dùng bản mới của repo, chọn và lưu tuyến như mục 3. Chạy:

```bash
bash laptop/run_selected_follow.sh --detour
```

Giữ L1 để chạy; thả L1 kết thúc lượt. Chỉ chạy một client `FollowPath` và một
chế độ điều khiển tại một thời điểm; không chọn tuyến mới trong khi thử.
`/nav2_follow_cmd` là lệnh ứng viên của controller. Chế độ đi vòng chỉ đưa lệnh
`/nav2_route_cmd` qua cổng motor khi gói còn hạn, L1 đang giữ và vùng LiDAR gần
xe thông thoáng. Chế độ cũ vẫn dùng lệnh không có `--detour`. Nếu có thông báo
không thể xác nhận action kết thúc, kiểm tra và khởi động lại action server
trước lượt sau. Có thể xem `/route_supervisor/active_path` trong ROS graph
trên Jetson; đường hiển thị trên laptop vẫn là tuyến tham chiếu.

Phạm vi kiểm thử ban đầu: một đích, không có mốc bắt buộc trung gian, tuyến
0,15–3,0 m, RPP đặt tốc độ tiến mong muốn 0,10 m/s. Tệp tuyến nhận cả
`[x, y]` và `[x, y, yaw]`. Bản thử dùng đường tròn ngoại tiếp hình bao
có thêm biên ước tính để kiểm tra mọi hướng, nên có thể loại lối hẹp mà xe vừa
đủ lọt. Cổng LiDAR gần xe có thể giữ dừng dù planner tìm thấy đường. Các giá
trị nhìn trước 0,40 m, tối đa 5 ứng viên trong 8 giây mỗi lượt tìm và dung sai
nhập 0,08 m / 0,25 rad là giá trị khởi đầu. Trước khi tăng tốc hoặc mở rộng
phạm vi, đo thời gian từ scan tới dừng và quãng dừng thực tế; chọn tầm kiểm
tra đủ cho quãng phản ứng, quãng dừng và biên dự phòng. Mã hiện tại không
chứng nhận được điều kiện này trên xe thật.

Thử trên sàn thoáng và sẵn sàng thả L1. Ghi log các ca: (1) không vật cản,
(2) đặt vật cản sau khi xe đã bắt đầu và chừa lối vòng, (3) chặn kín cả lối đi,
(4) ngắt scan hoặc thả L1. Với ca (2), lưu hai đường và đối chiếu các trạng
thái `HOLD_STOP → PLAN_DETOUR → FOLLOW_DETOUR → REJOIN_CHECK → FOLLOW_ROUTE`.
Đo thời gian lập đường và sai số nhập bằng log; kiểm tra lệnh bằng 0 trong
giai đoạn giữ dừng/tìm đường. Các trạng thái này xác nhận trình tự phần mềm;
cần đo quãng dừng trên xe để đánh giá chuyển động thực.

Chạy kiểm tra hình học trên PC (không cần ROS):

```bash
PYTHONPATH=jetson/navigation python3 -m unittest discover -s jetson/navigation/tests
```
