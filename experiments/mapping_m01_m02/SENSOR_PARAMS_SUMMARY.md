# Tổng hợp toàn bộ thông số cảm biến và cấu hình hệ thống (M01 & M02)

Tài liệu trích xuất trực tiếp từ thiết bị thật, log khởi chạy và `ros2 param dump` (lưu nguyên gốc trong thư mục `sensor_params/`).

## 1. LiDAR 2D — Slamtec RPLIDAR A1
- **Cổng ổn định:** `/dev/serial/by-path/platform-70090000.xusb-usb-0:2:1.0-port0` → `/dev/ttyUSB0` → `/dev/rplidar` (trong container `lidar-ros`)
- **Serial Number:** `B689FA89C7E19ECABCE499F03D5E5672`
- **Firmware / Hardware:** `Ver 1.29` / `Hardware Rev 7`, health status `0 (OK)`
- **Chế độ quét:** `Sensitivity`, tốc độ lấy mẫu `8 kHz`, tần số quét danh định `10,0 Hz` (thực đo `scan_time = 0,1466 s ≈ 6,82 Hz`, `1080` tia/vòng)
- **Dải góc & tầm đo:** `angle_min = -3,1241 rad`, `angle_max = +3,1416 rad`, `angle_increment = 0,005807 rad` (`0,333°`), `range_min = 0,15 m`, `range_max = 12,0 m`
- **Biến đổi tĩnh `base_link → laser`:** `x = +0,060 m`, `y = 0,000 m`, `z = +0,165 m`, `roll = 0`, `pitch = 0`, `yaw = π rad` (`180°`)

## 2. Odometry Laser — RF2O (`rf2o_laser_odometry`)
- **Tệp cấu hình:** `sensor_params/rf2o_bringup.launch.py`, `sensor_params/params_rf2o_laser_odometry.yaml`
- **Topic đầu vào / đầu ra:** `/scan` → `/odom_lidar` + TF `odom → base_link`
- **Khung tọa độ:** `base_frame_id = base_link`, `odom_frame_id = odom`, `freq = 10 Hz`

## 3. SLAM 2D — SLAM Toolbox (M01)
- **Tệp cấu hình:** `sensor_params/slam_toolbox_mecanum.yaml`, `sensor_params/params_slam_toolbox.yaml`
- **Độ phân giải bản đồ:** `resolution = 0,02 m/ô` (`2 cm`)
- **Bản đồ đầu ra:** `map_M01_20261215/map.yaml` & `map.pgm` (`200 × 205` ô, `origin = [-1,74; -1,53; 0]`, `occupied_thresh = 0,65`, `free_thresh = 0,25`)

## 4. Định vị — Nav2 AMCL (`nav2_amcl`, M02)
- **Tệp cấu hình:** `M02_amcl/m02_amcl.yaml`, `sensor_params/params_amcl.yaml`, `sensor_params/params_map_server.yaml`
- **Mô hình chuyển động:** `robot_model_type = nav2_amcl::OmniMotionModel` (chuyên cho xe đa hướng mecanum)
- **Số hạt:** `min_particles = 300`, `max_particles = 1000`
- **Ngưỡng cập nhật:** `update_min_d = 0,05 m`, `update_min_a = 0,10 rad`, `transform_tolerance = 0,4 s`
- **Khởi tạo:** `set_initial_pose = true`, `initial_pose = (0,0; 0,0; 0,0; yaw = 0,0)`

## 5. Tầng chấp hành & Cảm biến nội tại (ESP32 V3)
- **Vi điều khiển:** ESP32-D0WD-V3 (rev 3.1), MAC `28:56:2f:77:a6:d0`, UART `115200 baud`, giao thức `READY,MECANUM_TWIST_V3`
- **Cổng ổn định:** `/dev/serial/by-path/platform-70090000.xusb-usb-0:3.1:1.0-port0` → `/dev/ttyUSB1`
- **Hình học xe:** bán kính bánh `r = 0,047 m`, `lx = 0,092 m`, `ly = 0,1375 m`, kích thước bao `0,28 × 0,32 m`
- **Driver công suất (2 × TB6612FNG):** `STBY = GPIO4`, `PWM FL/FR/RL/RR = 26 / 5 / 27 / 23` (`20 kHz, 8-bit`), `IN1 = 21/18/13/16`, `IN2 = 22/19/14/17`, `GAIN = (1,000; 0,933; 0,960; 0,985)`, ramp đồng bộ `500 PWM/s`, watchdog lệnh `300 ms`
- **Bus I²C chung (`SDA = GPIO32`, `SCL = GPIO33`, `100 kHz`, timeout `20 ms`):**
  - **INA219 (`0x40`):** điện trở shunt `R100 = 100 mΩ`, thang `32 V / ±320 mV` 12-bit, đo `50 Hz` (`20 ms`), ngưỡng kiểm tra nguồn `VM ≥ 5,0 V`
  - **IMU (`0x68`, `WHO_AM_I = 0x70` — MPU6500 tương thích MPU6050):** thang gyro `±250 °/s` (`131 LSB/(°/s)`), DLPF mức 3 (`~42 Hz`), lấy mẫu `100 Hz` (`10 ms`), hiệu chuẩn zero-bias 100 mẫu tĩnh, lọc bậc nhất `τ = 80 ms` cho vòng PI
- **Bộ điều khiển vòng kín PI & giới hạn bản `v3_highcap_fw`:** `Kp = 1,20`, `Ki = 1,50`, `yawScale = 2,15`, `CORR_MAX = 0,45 rad/s`, `SCALE_X = 2,10`, `SCALE_Y = 2,60`, `TWIST_PWM_MAX = 160`, giới hạn lệnh `vx/vy ≤ 0,50 m/s`, `wz ≤ 1,20 rad/s`, lái tay `TWIST_V3_MANUAL = (0,30; 0,30; 0,80)`
