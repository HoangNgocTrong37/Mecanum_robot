# Tầng động cơ ESP32 V3

Firmware chính duy nhất nằm tại
[`esp32_mecanum_serial.ino`](../../esp32/esp32_mecanum_serial/esp32_mecanum_serial.ino).
Arduino-ESP32 core 3.x, board ESP32 Dev Module. Bridge trong thư mục này đã đối
chiếu với bộ V3 trên xe. Không sử dụng lại các lệnh PWM khác 0 của firmware V2.

Người vận hành dùng [RViz](../../docs/OPERATE_VI.md). Các thông tin dưới đây dành
cho lắp ráp/bảo trì; không cần nhập lệnh motor trực tiếp khi vận hành hằng ngày.

## Kết nối phần cứng

| Bánh thực tế | IN1 | IN2 | PWM | GAIN |
|---|---:|---:|---:|---:|
| FL trước trái | 21 | 22 | 26 | 1,000 |
| FR trước phải | 18 | 19 | **5** | 0,933 |
| RL sau trái | 13 | 14 | 27 | 0,960 |
| RR sau phải | 16 | 17 | 23 | 0,985 |

Hai driver TB6612FNG cùng STBY=GPIO4, GND chung với ESP32. VCC logic=3,3 V,
VM động cơ qua hạ áp 12 V. Không nối pin 4S trực tiếp vào VM hoặc nguồn logic.
GPIO25 không còn dùng cho PWM FR: đã chuyển dây sang GPIO5 do xung đột đo được
với đường SCL trên chiếc xe này.

I²C: SDA32, SCL33. INA219 địa chỉ 0x40; MPU ở 0x68, firmware có nhận dạng MPU6500
WHO_AM_I=0x70 của xe. Shunt đang cấu hình 100 mΩ. Khi thay cảm biến, động cơ,
bánh hoặc hình học xe, cần kiểm tra/hiệu chuẩn lại thay vì giữ nguyên hệ số.

## Giao thức USB

115200 baud, ASCII, kết thúc mỗi lệnh bằng LF. Mở cổng với DTR=False, RTS=False.
Giữ xe đứng yên khi khởi động để gyro lấy 100 mẫu hiệu chuẩn.

- `?`: trả `READY,MECANUM_TWIST_V3` và `INFO,FW_V3_HIGHCAP_PWM180`.
- `V,seq,vx_mm_s,vy_mm_s,wz_mrad_s`: yêu cầu vận tốc thân xe.
- `V,seq,0,0,0`: lệnh dừng có số thứ tự.
- `P` chỉ chấp nhận bốn PWM bằng 0 trong firmware này; lệnh P khác 0 bị từ chối.
- `T,ms,seq,FL,FR,RL,RR,timedOut`: PWM trước GAIN và trạng thái timeout.
- `S,ms,flags,wz_mrad_s,shunt_uV,bus_mV,current_mA,FL,FR,RL,RR,fault`: dữ liệu cảm biến.

T và S định kỳ khoảng 50 ms. Flags=7 khi gyro đã hiệu chuẩn/còn mới và INA hợp lệ;
trong lúc hiệu chuẩn chưa đủ mẫu, flags có thể chưa bằng 7. Bridge chỉ hoàn tất
bắt tay V3 khi có xác nhận lệnh 0 và các cảm biến sẵn sàng. Fault=0 là không lỗi.

Giới hạn lệnh V trong firmware: vx/vy ±500 mm/s, wz ±1200 mrad/s. PWM Twist tối đa
180, ramp 500 PWM/s, watchdog lệnh 300 ms. Cấu hình PI hiện tại Kp=1,20, Ki=1,50,
lọc gyro 80 ms, có chống bão hòa. Hệ số feedforward SCALE_X=2,10, SCALE_Y=2,60,
YAW_SCALE=2,15 là của xe đã thử, không phải hệ số dùng chung cho mọi xe.

Theo hệ ROS: x tiến, y trái, yaw dương ngược chiều kim đồng hồ nhìn từ trên xuống.
V3 dùng gyro/PI điều chỉnh tốc độ góc. Không có encoder: tốc độ từng bánh không
được đo và điều khiển phản hồi riêng. RF2O dùng LiDAR tạo odometry cho ROS;
không xuất wheel odometry giả từ PWM.

## Bố trí chương trình

- `mecanum_bridge.py`: bắt tay, nhận Twist, gửi lệnh V3; còn nhận dạng firmware
  PWM cũ để tương thích, nhưng bộ bàn giao hiện tại dùng V3.
- `control_core.py`: kiểm tra dữ liệu, chuyển đơn vị và parser phản hồi.
- `gamepad_receiver.py`: nhận dữ liệu lái tay hoặc cho phép bám tuyến, kiểm tra
  dữ liệu cảm biến/phản hồi trước khi phát yêu cầu chuyển động.
- `run_gamepad_host.sh`: chỉ chạy một container `mecanum-gamepad`, resolve
  `/dev/robot_esp32` thành thiết bị thật và ánh xạ vào `/dev/ttyUSB0` bên trong.

Tên cố định trên host không phụ thuộc số ttyUSB0/1. Giữ nguyên ổ USB đã đánh dấu;
cài quy tắc bằng `jetson/install_robot_devices.sh` trên Jetson khi lắp mới.
