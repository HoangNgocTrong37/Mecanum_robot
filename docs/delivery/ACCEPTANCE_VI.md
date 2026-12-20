# Nghiệm thu bản bàn giao — cập nhật 20/12/2026

| Hạng mục | Kết quả kiểm chứng |
|---|---|
| Cổng ESP32/LiDAR | Hai alias `/dev/robot_esp32`, `/dev/robot_lidar` cố định theo cổng USB; tự giữ image đầy đủ `mecanum-runtime:delivery-v3-20261215` khi đổi số `ttyUSB` |
| Hotspot và IP | Laptop `192.168.50.1` (`Mecanum-Hotspot`); Jetson `192.168.50.2` (`Mecanum-Robot`, gắn MAC, đã xóa vĩnh viễn Wi-Fi cũ `T4`/`Rua`); SSH `mecanum-jetson` đạt |
| Firmware/bridge | ESP32 `FW_V3_HIGHCAP_PWM180` (`115200 baud`, GPIO5 FR PWM, PI MPU6500/6050, chốt quá dòng INA219); bridge V3 khớp parser `±180` |
| Giao diện RViz tinh gọn | Đã build `libmapping_panel.so`; tự nạp bản đồ gần nhất khi mở; mặc định chọn đa điểm (chạy cả 1 điểm); bỏ chọn map cũ & `2D Pose Estimate`; giữ 4 đèn trạng thái + `Xóa điểm cuối` / `Xóa tuyến` |
| Quét & lưu bản đồ | Đã test sống `Tạo bản đồ mới` (tự dừng Nav2 cũ, lên `READY` ~4 s), `Lưu bản đồ` tự ghi đúng `initial_pose` hiện tại từ SLAM, `Kết thúc phiên quét` chuyển mượt sang Nav2 không chồng lớp |
| Chạy nhiều điểm + chỉnh đích đa hướng | Đã test thật tuyến 4 điểm liên tiếp (`20261215_172207_x72uq_zx.csv`): **4/4 đạt**, sai số đích `1,9 cm / 6,5°`, `poll_ms = 0,7–2,8 ms` qua UDP 20 Hz, bảo vệ vật cản 4 hướng |
| Kiểm thử đơn vị | **`29/29` đạt** (`2/2` motor PWM180 + `27/27` điều hướng, chỉnh đích đa hướng, chọn tuyến, container USB) |
| Bộ cài & biểu tượng | Đã cài và kiểm chứng trên laptop Ubuntu 24.04 (`Mecanum Robot`, `Wi-Fi Mecanum`); máy Linux sạch thứ hai & Ubuntu 22.04 cần kiểm thử thêm khi bàn giao máy mới |

## Cấu hình tốc độ, chỉnh đích đa hướng và heartbeat (cập nhật 16/12/2026)

- Firmware ESP32 nạp thực tế: `FW_V3_HIGHCAP_PWM180` (`MAX_PWM = 180`, `TWIST_PWM_MAX = 180`, `YAW_SCALE = 2,15`, `SCALE_X = 2,10`, `SCALE_Y = 2,60`, GPIO5 FR PWM).
- Nav2 RPP: `desired_linear_vel = 0,16 m/s`, `min_approach_linear_velocity = 0,10 m/s`, `regulated_linear_scaling_min_speed = 0,10 m/s`, `rotate_to_heading_angular_vel = 0,50 rad/s`, `max_angular_accel = 4,0 rad/s²`.
- Chỉnh đích đa hướng (`holonomic_align.py` + `follow_selected.py`): trong bán kính `22 cm` quanh từng điểm đích, chuyển mượt sang điều khiển đồng thời `(vx, vy, wz)` trong hệ thân xe (`FollowGate` hỗ trợ 4 hướng với vùng chặn LiDAR trước/sau/trái/phải + vòng thân `< 27 cm`).
- Kênh heartbeat chạy tuyến RViz (`rviz_navigation.py` ↔ `gamepad_receiver.py --follow --udp`): chạy **UDP 20 Hz** không chặn (tránh nghẽn TCP `500–1700 ms`), dừng tức thì khi bấm **Dừng xe**.
- Kết quả nghiệm thu thực tế lượt 4 điểm liên tiếp lúc `00:22` (`20261215_172207_x72uq_zx.csv`): **hoàn thành `4/4` điểm** (mã `0`), `poll_ms = 0,7–2,8 ms`, `peak_pwm = 150/180`, sai số tại đích 4/4: **`1,9 cm`** và **`6,5°`**. Unit test: `2/2` motor + `27/27` navigation đạt.

## Lỗi đã sửa trong quá trình tích hợp

- Rule udev 237 không hỗ trợ SYMLINK-=; đã bỏ và kiểm tra parser trước reload.
- Python 3.6 host không nhận subprocess text=True; đã dùng universal_newlines.
- Image cũ chưa chứa các gói Nav2 đã cài trong lớp ghi container. Đã khôi phục
  lớp đó thành image `mecanum-runtime:delivery-v3-20261215` và xác nhận node thật
  active. Helper sửa USB nay snapshot cả lớp ghi trước khi tạo lại container.
- Bổ sung kiểm tra thiếu package trước khi báo khởi động Nav2.

## Lưu ý khi giao cho máy khách mới

1. Giao kèm 2 thành phần: (a) gói mã nguồn `.tar.gz` + file `.sha256`, và (b) file thông tin mạng riêng `network.json` (chứa SSID/mật khẩu Wi-Fi `Mecanum-Robot`, cố ý không nằm trong gói mã nguồn hay GitHub).
2. Trên máy khách Ubuntu 24.04/22.04 mới, chạy lần lượt `configure_hotspot.py --credentials <network.json> --start` rồi `bash laptop/install_laptop.sh --install-deps --pair` theo `docs/LAPTOP_LINUX_VI.md`.
3. Nếu bật nguội Jetson mà LiDAR quay nhưng chưa xuất `/scan` (sụt áp UART lúc khởi động), rút-cắm lại dây USB LiDAR 1 nhịp rồi mở lại `Mecanum Robot` hoặc bấm `Tạo bản đồ mới`.
