# Cài laptop Linux khác cho xe đã bàn giao

Đây là các bước **cài lần đầu**. Sau đó người vận hành mở biểu tượng
**Mecanum Robot** và làm theo [hướng dẫn vận hành RViz](OPERATE_VI.md).
Không cần chép khóa SSH riêng của laptop cũ sang laptop mới.

Bộ cài chọn Ubuntu 24.04 / ROS 2 Jazzy hoặc Ubuntu 22.04 / ROS 2 Humble theo hệ
điều hành. Đã build và chạy bộ cài trên Ubuntu 24.04 hiện tại; máy mới và Ubuntu
22.04 cần nghiệm thu riêng. Debian/Fedora và các bản Linux khác chưa có bộ cài
đã kiểm tra. Jetson giữ ROS 2 Humble trong Docker, ESP32 dùng firmware V3.

## 1. Cài ROS 2, RViz2 và plugin khi máy đang có Internet (chỉ làm 1 lần)

Chỉ cần chép duy nhất 1 file **`mecanum-robot.tar.gz`** vào máy mới (gói đã tích hợp
sẵn tên Wi-Fi cố định `Mecanum-Robot`, mật khẩu khớp với xe, IP `192.168.50.1`/`192.168.50.2`
và MAC Jetson; không cần chép khóa SSH của máy cũ).

> **Với laptop chỉ có 1 card Wi-Fi duy nhất:** luôn chạy Bước 1 (`--deps-only`)
> **trước** khi bật hotspot robot, vì khi bật hotspot card Wi-Fi sẽ chuyển sang phát
> mạng riêng cho xe.

1. Kết nối máy vào Wi-Fi Internet bình thường, giải nén gói rồi cài toàn bộ ROS 2 + RViz2 + plugin:

```bash
cd ~
tar -xzf ~/Downloads/mecanum-robot.tar.gz
cd ~/Mecanum_robot
bash laptop/install_laptop.sh --deps-only
```

## 2. Cố định Hotspot (ưu tiên cao nhất) và ghép khóa SSH với Jetson (chỉ làm 1 lần)

1. Chạy lệnh tạo & bật hotspot — script **tự nhận diện card Wi-Fi**, tự nạp sẵn
   SSID `Mecanum-Robot` + mật khẩu cố định và đặt **quyền ưu tiên cao nhất (`autoconnect=yes`, `priority=999`)**:

```bash
/usr/bin/python3 laptop/configure_hotspot.py --start
```

2. Bật nguồn xe, đợi **~40 giây** để Jetson tự kết nối vào hotspot ở IP `192.168.50.2`
   (kiểm tra bằng `ping -c 3 192.168.50.2`).

3. Ghép khóa SSH cho laptop mới *(nhập mật khẩu tài khoản `trong` trên Jetson 1 lần, gõ `yes` nếu hỏi host key)*:

```bash
bash laptop/install_laptop.sh --pair
```

Sau bước này, mỗi lần khởi động laptop, hotspot `Mecanum-Robot` có quyền ưu tiên cao nhất
và tự bật sẵn; chỉ cần bật xe và mở biểu tượng **Mecanum Robot** ngoài Desktop.
Khi muốn tạm tắt hotspot để máy vào lại Wi-Fi Internet thường:

```bash
bash laptop/robot_network.sh off
```

Cách thiết lập kho ROS dựa trên [tài liệu ROS 2 chính thức](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/_Apt-Repositories.rst).
Nếu apt báo lỗi phụ thuộc, xử lý kho Ubuntu/ROS trước khi tiếp tục; bộ cài không
thực hiện nâng cấp toàn bộ hệ điều hành.

## 3. Ghép tay cầm

Ghép bằng USB hoặc Bluetooth trong Settings Ubuntu. Kiểm tra `/dev/input/js*`
thuộc user hoặc user có quyền đọc. Nếu chưa có quyền, quản trị viên cấu hình
quyền thiết bị tay cầm rồi đăng nhập lại. Không cần cài ROS trên tay cầm.

Bộ mã dùng nút Linux L1 mã 310; các trục mã 1, 0, 3. Tay cầm có ánh xạ khác cần
cấu hình tương ứng trước khi bàn giao. Lái tay vẫn dùng L1 + cần analog.

## 4. Mở ứng dụng

Mở **Mecanum Robot** trên Desktop hoặc trong menu ứng dụng. Ứng dụng tự bật
hotspot đã cấu hình rồi mở bảng điều khiển RViz. **Wi-Fi Mecanum** chỉ bật mạng.

Cấu hình SSH/ROS lưu ở `~/.config/mecanum/jetson.env`, ngoài repo. Trình mở RViz
tự nạp file này; không cần source bằng tay mỗi lần. Có thể di chuyển repo rồi
chạy lại bộ cài để cập nhật đường dẫn các biểu tượng.

Các bước bật hotspot, quét/lưu bản đồ, chọn 1 hoặc nhiều điểm và chạy/dừng tuyến
đều nằm trong [hướng dẫn vận hành](OPERATE_VI.md).

## 5. Cập nhật phần mềm trên Jetson

Dành cho người bảo trì, không phải thao tác hằng ngày. Khi laptop và Jetson cùng
ở mạng robot, từ thư mục mã mới, chép đồng bộ cả phần điều hướng và phần động cơ:

```bash
scp jetson/navigation/{ensure_lidar_container,route_selection,stream_map,holonomic_align,follow_selected,mapping_session_worker,manage_maps}.py \
  jetson/navigation/nav2_follow.yaml \
  trong@192.168.50.2:/home/trong/lidar_test/

scp jetson/motor/{control_core,gamepad_receiver,keyboard_drive,mecanum_bridge}.py \
  jetson/motor/run_gamepad_host.sh \
  trong@192.168.50.2:/home/trong/mecanum_ros2_usb/
```

Các file cấu hình Nav2/LiDAR, image Docker và workspace RF2O phải được triển khai
đúng phiên bản trên Jetson trước. Đổi máy laptop không cần nạp lại firmware ESP32.
Cài quy tắc cổng và profile Wi-Fi Jetson một lần theo `jetson/install_robot_devices.sh`
và `jetson/install_robot_network.py`; hai bước này cần sudo trên Jetson.
