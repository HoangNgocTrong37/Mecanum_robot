# Bộ mã nguồn thí nghiệm & phân tích thực nghiệm (`experiments/`)

Thư mục này đóng gói toàn bộ mã chạy thí nghiệm, cấu hình ROS 2 / Nav2, script phân tích, báo cáo tổng hợp và hình vẽ thực nghiệm cho xe mecanum (ESP32 V3 + Jetson Nano 2GB + RPLIDAR A1 + INA219 + MPU6500/6050).

*(Các gói rosbag nhị phân `.db3` dung lượng lớn không đưa vào Git; toàn bộ bản gốc được lưu kèm trên Google Drive.)*

## Cấu trúc thư mục

| Thư mục | Nội dung |
|---|---|
| [`esp32_v3/tn3_g_pi/`](esp32_v3/tn3_g_pi/) | TN3 vòng kín **G+PI** giữ hướng chạy thẳng bằng RF2O (`run.py`, `analyze.py`, `REPORT_PROGRESS.md`). |
| [`esp32_v3/tn4_ina219/`](esp32_v3/tn4_ina219/) | TN4 **ramp 500 PWM/s**, đo dòng thực **INA219 100 Hz** (3×A, 3×B, 3×C) và thử chốt bảo vệ quá dòng `OC1` (`run_tn4.py`, `analyze_tn4.py`, `tn4_firmware/`, `REPORT_TN4.md`). |
| [`esp32_v3/tn5_v3/`](esp32_v3/tn5_v3/) | TN5 quỹ đạo **hình vuông `0,70 m`** (3 lượt) và **quay tại chỗ 360°** (3 trái + 3 phải) qua `/cmd_vel` + cầu nối V3 (`run_tn5.py`, `analyze_tn5.py`, `tn5_firmware/`, `REPORT_TN5.md`). |
| [`esp32_v3/TONG_HOP_CHUONG_4_ESP32_V3.md`](esp32_v3/TONG_HOP_CHUONG_4_ESP32_V3.md) | Báo cáo kiểm kê & tổng hợp Chương 4 tầng chấp hành ESP32 V3. |
| [`mapping_m01_m02/`](mapping_m01_m02/) | **M01** quét bản đồ vòng kín (`RF2O + SLAM Toolbox`, bản đồ `map_M01_20261215`) và **M02** kiểm định định vị **AMCL (`OmniMotionModel`)** qua 7 mốc (`m01_record.py`, `m02_sample.py`, `capture_rviz.py`, `analyze_m01_m02.py`, `sensor_params/`, `REPORT_M01_M02.md`, `figures/`). |
| [`nav2_tn1_tn5/`](nav2_tn1_tn5/) | Phân tích, bảng số liệu, đồ thị và báo cáo chuỗi điều hướng **Nav2 TN1 – TN5** (`analyze_nav2.py`, `nav2_trials_summary.csv`, `nav2_summary.json`, `REPORT_NAV2_TN1_TN5.md`, `figures/`). Mã chạy thực thời trên Jetson nằm tại [`../jetson/navigation/nav2_exp/`](../jetson/navigation/nav2_exp/). |

## Tóm tắt kết quả nổi bật (thực đo 15/12/2026)
- **Tầng chấp hành ESP32 V3:** dòng kênh đo thực từ INA219 đạt chỉ tiêu `<= 1,0 A/kênh`, chốt quá dòng tự kéo `STBY = LOW` đúng sau `200 ms`; quay tại chỗ 360° vòng kín PI bám sát góc mục tiêu và giảm mạnh trôi tâm so với vòng hở.
- **M01 & M02:** bản đồ vòng kín `map_M01_20261215` sạch và ổn định; AMCL `OmniMotionModel` định vị đạt dung sai trên các mốc kiểm tra.
- **Nav2 TN1 – TN5 (tuyến 3 góc `5,89 m` $O \to A \to B \to G$):**
  - **TN1 (thông thoáng):** Mode A `4/5` đạt (TB `32,27 s`, $e_{\perp,\text{RMS}} = 6,41\text{ cm}$), Mode B `4/5` đạt (`4/4` sau tăng bán kính chuyển chặng góc $B$, TB `31,81 s`, $e_{\perp,\text{RMS}} = 7,01\text{ cm}$).
  - **TN2 (bị chắn có lối vòng, `n = 3`):** Mode A dừng an toàn `3/3` trước hộp (`0/3` tới đích); Mode B tái quy hoạch đường vòng trong `0,21–0,25 s`, qua mốc bắt buộc $B$ và về tới $G$ (`2/3` tổng thể, `2/2` sau nâng `TF_TIMEOUT = 700 ms`, hở mép xe min `8,10–12,70 cm`).
  - **TN3 (bít kín lối vòng):** cả A và B đều dừng an toàn `100%`, giữ dừng `> 8 s`, `0` tự chạy lại (Mode B hủy sớm từ góc $A$ với khoảng hở `31,80 cm`).
  - **TN4 (mất `/scan`, TF sống):** trễ ngắt lệnh **`352,8 ms`** (`PWM → 0` sau `402,7 ms`), giữ chốt `SCAN_LOSS` khi `/scan` phục hồi, `0` tự chạy lại.
  - **TN5 (mất TF, `/scan` sống):** trễ ngắt lệnh **`870,4 ms`** (`PWM → 0` sau `920,0 ms`), giữ chốt `TF_LOSS` khi TF phục hồi, chỉ chạy lại sau giải chốt tường minh `/exp/arm`.
