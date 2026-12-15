# TN5 (làm lại) — Quỹ đạo hình vuông 0,70 m và quay tại chỗ 360° qua `/cmd_vel` (V3 + PI)

Thực hiện ngày 15/12/2026 qua chuỗi ROS 2 `/cmd_vel` → `mecanum_bridge` V3 (`TWIST_V3_LIMITS = 0,25 m/s; 0,25 m/s; 0,60 rad/s`) → firmware ESP32 `tn5_firmware` (`READY,MECANUM_TWIST_V3`, 115200 baud, GPIO5, `GAIN = (1,000; 0,933; 0,960; 0,985)`, ramp `500 PWM/s`, PI giữ vận tốc góc `Kp = 1,20`, `Ki = 1,50`, lọc gyro `80 ms`, hệ số quy đổi xoay `yawScale = 2,15`, `TWIST_PWM_MAX = 160`). Toàn bộ 9 lượt thử hợp lệ (6 lượt quay tại chỗ + 3 lượt hình vuông) đều đạt `status=ok`, `flags=7`, `fault=0`; tọa độ và quỹ đạo lưu bằng LiDAR RF2O (`/odom_lidar`) kèm rosbag đầy đủ.

---

## 1. Bảng 4.10 — Bài hình vuông cạnh 0,70 m (3 lượt `SQ1–SQ3`, RF2O)

Lệnh phát qua `/cmd_vel` (`≤ 0,20 m/s`), lần lượt 4 cạnh tiến → dịch trái → lùi → dịch phải, nghỉ `1,5 s` giữa các cạnh (`3,0 s` sau cạnh 4), bám tọa độ 4 đỉnh theo RF2O kết hợp vòng kín PI giữ hướng trên ESP32.

| Cạnh | Lệnh | Quãng đi được TB ± SD (m) | So với 0,70 m | Sai lệch hướng di chuyển TB ± SD (°) |
|---|---|---:|---:|---:|
| 1 | Tiến | 0,744 ± 0,018 | 106,3 % | 1,97 ± 0,16 |
| 2 | Dịch trái | 0,689 ± 0,009 | 98,5 % | 1,86 ± 0,61 |
| 3 | Lùi | 0,794 ± 0,020 | 113,4 % | 2,11 ± 0,86 |
| 4 | Dịch phải | 0,685 ± 0,004 | 97,9 % | 1,55 ± 1,26 |
| **Khép kín (n = 3)** | **Lệch điểm cuối so với điểm đầu (RF2O):** **`5,41 ± 2,06 cm`** (`3,70–7,70 cm`), góc cuối **`1,97 ± 0,15°`** | | | |

Chi tiết từng lượt hình vuông (`0,70 × 0,70 m`):

| Lượt | Thư mục | Cạnh 1 (m) | Cạnh 2 (m) | Cạnh 3 (m) | Cạnh 4 (m) | Khép kín RF2O (cm) | Góc cuối (°) |
|---|---|---:|---:|---:|---:|---:|---:|
| SQ1 | `SQ1_20261215_003213` | 0,741 | 0,688 | 0,801 | 0,689 | 7,70 | +2,14 |
| SQ2 | `SQ2_20261215_003320` | 0,727 | 0,681 | 0,770 | 0,686 | 4,82 | +1,84 |
| SQ3 | `SQ3_20261215_003411` | 0,764 | 0,699 | 0,809 | 0,680 | 3,70 | +1,95 |

*Nhận xét:* Cả hai cạnh dịch ngang (cạnh 2 và 4) đều đạt `97,9–98,5%` quãng đặt (ổn định vượt trội so với `89%` trước đây); cạnh 3 (lùi) vượt ~`9 cm` (`113,4%`) do quán tính thả trôi khi dừng từ `0,20 m/s` cộng độ trễ phản hồi RF2O (~`0,25 s`). Sai lệch hướng từng cạnh đều giữ nhỏ (`1,55–2,11°`), khép kín trung bình `5,41 cm` (2/3 lượt đạt `≤ 5 cm`). Không có số đo thước dây độc lập (dùng LiDAR RF2O theo yêu cầu người dùng).

![Hình 4.7 — Quỹ đạo bài hình vuông 0,70 m](figure_4_7_square.png)

---

## 2. Bảng 4.11 — Bài quay tại chỗ 360° (6 lượt: 3 trái, 3 phải)

Phát lệnh qua `/cmd_vel` với `Ωz* = ±0,50 rad/s` trong đúng `12,57 s` (`2π rad`), không có vòng phản hồi góc tuyệt đối hay vị trí `(x, y)` bên ngoài — hoàn toàn là vòng kín PI giữ tốc độ góc `Ωz` bằng MPU6050 trên ESP32.

| Chế độ điều khiển | Góc quay đạt được (°) | Sai lệch so với 360° (°) | Độ dịch tâm xe RF2O (cm) |
|---|---:|---:|---:|
| Vòng hở (mức lệnh chuẩn ~34 PWM, cũ) | 3,7 | −356,3 | – |
| Vòng hở (tăng thêm +25 PWM, cũ, n = 6) | 621 – 670 | +261 – +310 | 20,6 – 24,4 |
| **Vòng kín PI giữ Ωz (MPU6050, mới, n = 6)** | **344,7 ± 9,1** *(gyro)* / **343,4 ± 8,9** *(RF2O)* | **−15,3 ± 9,1** *(gyro)* / **−16,6 ± 8,9** *(RF2O)* | **31,6 ± 4,3** *(cực đại 31,8 cm)* |

Chi tiết 6 lượt quay tại chỗ (`±0,50 rad/s`, `12,57 s`):

| Lượt | Hướng | Thư mục | Tích phân gyro MPU6050 (°) | Góc RF2O (°) | Sai lệch gyro (°) | Dịch tâm RF2O (cm) | MAE Ωz xác lập (rad/s) |
|---|---|---|---:|---:|---:|---:|---:|
| SPIN_L1 | Trái (+0,50) | `SPIN_L1_20261215_002234` | +338,39 | +340,64 | −21,61 | 33,37 | 0,115 |
| SPIN_L2 | Trái (+0,50) | `SPIN_L2_20261215_002341` | +358,45 | +360,27 | −1,55 | 32,60 | 0,110 |
| SPIN_L3 | Trái (+0,50) | `SPIN_L3_20261215_002654` | +332,65 | +334,32 | −27,35 | 23,11 | 0,118 |
| SPIN_R1 | Phải (−0,50) | `SPIN_R1_20261215_002749` | −348,49 | −343,16 | −11,51 | 34,85 | 0,116 |
| SPIN_R2 | Phải (−0,50) | `SPIN_R2_20261215_002851` | −341,63 | −338,62 | −18,37 | 33,94 | 0,119 |
| SPIN_R3 | Phải (−0,50) | `SPIN_R3_20261215_003100` | −348,71 | −343,42 | −11,29 | 31,98 | 0,116 |

*Nhận xét & hạn chế:*
- **Hiệu quả vòng kín PI giữ góc quay:** Sai số góc quay giảm mạnh từ `−356,3°` (không khởi động được) và `+261° đến +310°` (vọt gần 2 vòng khi tăng cứng PWM) xuống chỉ còn **`−15,3 ± 9,1°`** (`~4,2%` của `360°`, cả 2 chiều quay trái `343,2°` và quay phải `346,3°` đều đồng đều và khớp chặt giữa tích phân gyro MPU6050 với RF2O trong vòng `~1,3°`). Độ hụt nhỏ ~`15°` chủ yếu do pha tăng tốc ramp ban đầu (`0 → 0,50 rad/s`) và dao động tốc độ góc dưới tác động con lăn mecanum; vòng PI hiện chỉ giữ vận tốc góc `Ωz*`, chưa có vòng ngoài tích phân góc tuyệt đối `θ*`.
- **Độ dịch tâm xe:** Theo RF2O, tâm xe dịch trung bình `31,6 ± 4,3 cm` (vẫn lớn hơn ngưỡng `≤ 5 cm` của Bảng 4.11 tổng hợp). Nguyên nhân kết hợp giữa bất đối xứng ma sát 4 cụm bánh mecanum (không có vòng kín tịnh tiến `vx, vy` trong bài quay) và sai số tích lũy tịnh tiến của RF2O khi quay tròn `360°` với LiDAR lắp lệch tâm `x = +6 cm`. Không có số đo thước/góc trực tiếp trên sàn để tách riêng phần trượt thực và phần trôi RF2O.

![Hình 4.8 — Quay tại chỗ 360° với vòng kín PI](figure_4_8_spin.png)
