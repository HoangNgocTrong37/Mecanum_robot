# ESP32 Mecanum Firmware V3 (`MECANUM_TWIST_V3`)

Firmware vận hành V3 cho ESP32-WROOM-32 trên xe mecanum 4 bánh (TB6612FNG + INA219 + MPU6500/MPU6050).

## Điểm nâng cấp chính so với V2 (`esp32_mecanum_serial`)
- **Định chân phần cứng an toàn I²C:** chân PWM bánh trước-phải (FR) cố định ở **GPIO5** (không dùng GPIO25 vì làm kéo thấp đường SCL của I²C).
- **Cảm biến tích hợp qua I²C (`GPIO21/GPIO22`):**
  - **MPU6500/MPU6050:** hiệu chuẩn bias lúc khởi động, đọc tốc độ góc $\Omega_z$ để chạy **vòng kín PI giữ hướng / quay tại chỗ** (`KP = 1.20`, `KI = 1.50`, lọc thông thấp $\tau = 80\text{ ms}$, `YAW_SCALE = 2.15`, `CORR_MAX = 0.45`).
  - **INA219 (`0x40`):** giám sát điện áp bus `12 V` và dòng nguồn `mA` thời gian thực; tích hợp **chốt bảo vệ quá dòng** tự kéo `STBY = LOW` và giữ lỗi cho đến khi reset/giải chốt.
- **Giao thức nối tiếp `115200 baud` (`READY,MECANUM_TWIST_V3`):**
  - Nhận lệnh vận tốc SI `V,<seq>,<vx_mm_s>,<vy_mm_s>,<wz_mrad_s>` (giới hạn dây `|vx|, |vy| <= 500 mm/s`, `|wz| <= 1200 mrad/s`).
  - Hệ số quy đổi đã hiệu chuẩn thực nghiệm: `SCALE_X = 2.10`, `SCALE_Y = 2.60`, `GAIN = (1000, 933, 960, 985)`, `ramp = 500 PWM/s`, `TWIST_PWM_MAX = 160`, `MAX_PWM = 180`.
  - Phát telemetry cảm biến `S,...` (bus `mV`, dòng `mA`, $\Omega_z$, 4 kênh PWM, cờ trạng thái, mã lỗi) tương thích ngược với `jetson/motor/mecanum_bridge.py` và `jetson/navigation/nav2_exp/nav2_safety_bridge.py`.

## Biên dịch chuẩn bằng `arduino-builder`
> Lưu ý: luôn chỉ định đầy đủ `FlashFreq=80,CPUFreq=240,LoopCore=1` để khớp phân vùng ESP32-WROOM-32 (tránh dùng FQBN rút gọn `esp32:esp32:esp32` mặc định `FlashFreq=40`).

```bash
FQBN="esp32:esp32:esp32:PSRAM=disabled,PartitionScheme=default,CPUFreq=240,FlashMode=qio,FlashFreq=80,FlashSize=4M,UploadSpeed=921600,LoopCore=1,EventsCore=1,DebugLevel=none,EraseFlash=none"
```
