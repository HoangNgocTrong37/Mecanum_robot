# Tổng hợp hoàn thiện Chương 4 — Thực nghiệm tầng chấp hành ESP32 (V3: INA219 + MPU6050/6500 + PI)

Cập nhật ngày 15/12/2026. Toàn bộ 5 nhóm thí nghiệm (`TN1` → `TN5`) đã có dữ liệu thực đo đầy đủ trên nguyên mẫu xe mecanum (cả rosbag, CSV gốc và hình vẽ). Tài liệu này đối chiếu mọi ô `[…]` trong `DATN_Tang_chap_hanh_mecanum_cap_nhat_INA219_MPU6050.docx` và đưa ra bảng số liệu hoàn chỉnh, trung thực kèm các điểm cần đồng bộ nội dung khi hoàn thiện đồ án.

---

## 1. Trạng thái hoàn thành toàn bộ TN1 – TN5

| TN | Nội dung | Trạng thái dữ liệu | Thư mục nguồn (laptop) |
|---|---|---|---|
| **TN1** | Khởi động an toàn, giao thức, timeout, ánh xạ kênh + xác minh I²C kép sau đổi GPIO5 | **Đủ 100%** (10 lần reset, 20 `?`, 648 gói T, 3/3 reset cảm biến kép GPIO5) | Bảng 4.3 gốc + `Jetson:~/firmware_v3_upload/gpio5/verify_dual_sensors.jsonl` |
| **TN2** | Đặc tính PWM–tốc độ, GAIN và hiệu chỉnh vòng kín PI `Ωz` (`0,50 rad/s`) | **Đủ 100%** (GAIN/PWM cũ + 3 chuỗi PI: không lọc, lọc 80 ms, A/B `yawScale`) | `/home/tronghoang/Downloads/PI_section43/`, `PI_retune/`, `PI_AB/` |
| **TN3** | Chạy thẳng 3 s (PWM 50): đối chiếu `N`, `G`, `O` và `G + PI` | **Đủ 3/3 lượt** (`GPI1–GPI3`, RF2O, không đo thước) | `/home/tronghoang/Downloads/TN3_G_PI/` |
| **TN4** | Ramp `500 PWM/s`, đo dòng thực INA219 (`A`, `B`, `C`) và chốt quá dòng `> 200 ms` | **Đủ 9/9 lượt đo + 1/1 chốt quá dòng `OC1`** | `/home/tronghoang/Downloads/TN4_INA219/` |
| **TN5** | Quỹ đạo hình vuông `0,70 m` (`3/3`) và quay tại chỗ `360°` (`6/6`) qua `/cmd_vel` + PI | **Đủ 3/3 vuông + 6/6 quay** (RF2O + tích phân gyro MPU6050) | `/home/tronghoang/Downloads/TN5_V3/` |

---

## 2. Số liệu hoàn chỉnh để điền các vị trí `[…]` trong báo cáo

### 2.1. Tóm tắt đồ án (đoạn `[33]`)
- Chạy thẳng: bù GAIN kết hợp vòng PI giảm lệch hướng trung bình từ `9,42°` xuống **`0,74°`** *(RF2O, n = 3; lưu ý độ lệch chuẩn `0,68°` và quãng tiến ngắn hơn ở PWM thấp 50)*.
- TN4 PWM 120 (INA219): dòng đỉnh quy đổi mỗi kênh là **`0,37 A`** khi khởi động, **`0,38 A`** khi đảo chiều và **`0,42 A`** (cực đại `0,45 A`) khi dịch trái — đều nằm sâu dưới giới hạn `1,0 A`/kênh của TB6612FNG; cơ chế chốt quá dòng ngắt `STBY = LOW` đúng sau `200 ms`.
- TN5 hình vuông cạnh `0,70 m` (n = 3, RF2O): sai số vị trí khép kín trung bình **`5,41 cm`** (`3,70–7,70 cm`), góc cuối `1,97°`.
- TN5 quay tại chỗ `360°` (n = 6, PI): góc quay đạt **`344,7 ± 9,1°`** (tích phân gyro; RF2O `343,4 ± 8,9°`) với độ dịch tâm RF2O **`31,6 ± 4,3 cm`**.

### 2.2. Mục 4.3 — Hiệu chỉnh PI giữ vận tốc góc (`0,50 rad/s`, `u_I,max = ±0,10 rad/s`)
*(Điền bảng `[409]` — chọn đúng 3 bộ tiêu biểu từ `PI_retune` & `PI_AB` với cùng lọc gyro `80 ms`, hoặc đối chiếu kèm chuỗi không lọc `PI_section43`):*

| Bộ tham số | `Kp; Ki; u_I,max` | Lọc gyro / `yawScale` | Thời gian xác lập `t_s` (±5%) | Độ vọt lố gyro gốc (%) | MAE 1 s cuối: gốc / lọc (rad/s) |
|---|---|---|---|---:|---:|
| 1. Chỉ có P (`Ki = 0`) | `0,08; 0; –` *(hoặc không lọc `0,35; 0; –`)* | `80 ms / 2,30` *(không lọc / `2,30`)* | Chưa đạt trong 3,5 s | `58,3` *(`50,4`)* | `0,100` / `0,091` *(`0,099`)* |
| 2. PI P-thấp / sơ bộ | `0,08; 0,60; ±0,10` *(hoặc `0,35; 0,60; ±0,10`)* | `80 ms / 2,30` *(không lọc / `2,30`)* | Chưa đạt trong 3,5 s | `80,6` *(`56,1`)* | `0,145` / `0,112` *(`0,109`)* |
| **3. PI chọn chốt** | **`1,20; 1,50; ±0,10`** | **`80 ms / 2,15`** | **Chưa đạt trong 3,5 s** *(do rung con lăn)* | **`49,8`** | **`0,067` / `0,040`** |

- Hình đối chiếu: `PI_section43/analysis/omega_response.png`, `PI_retune/analysis/omega_response.png`, `PI_AB/response.png`.

### 2.3. Mục 4.4 — Bảng 4.7: Chạy thẳng 3 s theo RF2O (TB ± SD mẫu, n = 3)

| Phương án | Quãng tiến `Δx` (m) | Lệch ngang `Δy` (cm) | Lệch hướng `\|Δθ\|` (°) |
|---|---:|---:|---:|
| N – không bù | 0,454 ± 0,043 | +2,86 ± 7,56 | 9,42 ± 6,41 |
| G – GAIN | 0,445 ± 0,085 | +2,02 ± 0,90 | 1,16 ± 0,26 *(1,17 làm tròn)* |
| O – bù độ lệch | 0,747 ± 0,021 | +2,39 ± 2,18 | 2,34 ± 1,81 |
| **G + PI (vòng kín `Ωz`)** | **0,203 ± 0,103** | **+6,54 ± 1,83** | **0,74 ± 0,68** |

- Hình 4.4: `/home/tronghoang/Downloads/TN3_G_PI/figure_4_3.png` (`.pdf`).

### 2.4. Mục 4.5 — Bảng 4.9: Số liệu đo thực tế INA219 và dự báo mô hình ở PWM 120 (`D = 0,471`)

| Tình huống | Đại lượng | Đo, có ramp | Mô hình, có ramp | Mô hình, không ramp |
|---|---|---:|---:|---:|
| Khởi động `0 → 120` | Gia tốc lớn nhất | 1,55 m/s² *(TN4 gốc)* | 1,90 m/s² | 2,76 m/s² |
| | Dòng lớn nhất mỗi động cơ | **0,37 A** *(TB 0,369; max 0,373 A; INA219)* | 0,45 A | 0,58 A |
| Đảo chiều `120 → −120` | Gia tốc lớn nhất | 2,60 m/s² *(TN4 gốc)* | 2,73 m/s² | 7,58 m/s² |
| | Dòng lớn nhất mỗi động cơ | **0,38 A** *(TB 0,385; max 0,396 A; INA219)* | 0,45 A | 1,00 A |
| Dịch trái (C, bổ sung) | Dòng lớn nhất mỗi động cơ | **0,42 A** *(max 0,449 A; `V_M,min = 12,144 V`)* | – | – |

- Chốt quá dòng `OC1`: `I_max = 0,35 A` (`> 200 ms`), ngắt chính xác tại `200 ms`, `STBY = LOW`, `fault = 2`, Jetson giữ lệnh `0` (`54/54` gói TX).
- Hình 4.6: `/home/tronghoang/Downloads/TN4_INA219/figure_4_5_tn4.png` (`.pdf`) và hình phụ `figure_tn4_ina219_oc.png`.

### 2.5. Mục 4.6 — Bảng 4.10 & Bảng 4.11 (TN5)

**Bảng 4.10 — Bài hình vuông cạnh 0,70 m (RF2O, n = 3):**

| Cạnh | Lệnh | Quãng đi được TB ± SD (m) | So với 0,70 m | Sai lệch hướng TB ± SD (°) |
|---|---|---:|---:|---:|
| 1 | Tiến | 0,744 ± 0,018 | 106,3 % | 1,97 ± 0,16 |
| 2 | Dịch trái | 0,689 ± 0,009 | 98,5 % | 1,86 ± 0,61 |
| 3 | Lùi | 0,794 ± 0,020 | 113,4 % | 2,11 ± 0,86 |
| 4 | Dịch phải | 0,685 ± 0,004 | 97,9 % | 1,55 ± 1,26 |
| **Khép kín** | **Lệch cuối RF2O: `5,41 ± 2,06 cm` (`3,70–7,70 cm`), góc cuối `1,97 ± 0,15°`** | | | |

**Bảng 4.11 — Bài quay tại chỗ 360° (`±0,50 rad/s`, `12,57 s`):**

| Chế độ điều khiển | Góc quay đạt được (°) | Sai lệch góc (°) | Độ dịch tâm xe RF2O (cm) |
|---|---:|---:|---:|
| Vòng hở (~34 PWM, cũ) | 3,7 | −356,3 | – |
| Vòng hở (+25 PWM, cũ, n = 6) | 621 – 670 | +261 – +310 | 20,6 – 24,4 |
| **Vòng kín PI giữ `Ωz` (MPU6050, n = 6)** | **344,7 ± 9,1** *(gyro)* / **343,4 ± 8,9** *(RF2O)* | **−15,3 ± 9,1** | **31,6 ± 4,3** |

- Hình 4.7: `/home/tronghoang/Downloads/TN5_V3/figure_4_7_square.png` (`.pdf`).
- Hình 4.8: `/home/tronghoang/Downloads/TN5_V3/figure_4_8_spin.png` (`.pdf`).

### 2.6. Mục 4.7 — Bảng 4.12: Đối chiếu tổng hợp với chỉ tiêu thiết kế

| Chỉ tiêu | Ngưỡng | Kết quả thực nghiệm | Đánh giá |
|---|---|---|---|
| Khởi động an toàn | Một READY < 2 s; PWM = 0 trước lệnh | 150,3 ms; 648/648 gói T = 0; không giật bánh | **Đạt** |
| Chu kỳ phản hồi | 50 ± 2 ms | 50 ms (Jetson nhận 49,0–51,0 ms) | **Đạt** |
| Cờ hết hạn ESP32 | 300–360 ms | 308,8–344,6 ms | **Đạt** *(ở bài PWM 0)* |
| Thứ tự kênh & chiều quay | Khớp Bảng 2.2 | Đúng 4 bánh và 3 tổ hợp | **Đạt** |
| Đồng đều tốc độ sau bù | ≤ 5 % trong PWM 60–160 | 3,0–4,3% (ước lượng); đo đủ 4 bánh tại PWM 70: 4,6% | **Đạt tại PWM 70** *(FL/RL dải rộng ước lượng)* |
| Bám vận tốc góc bằng PI | Ổn định quanh 0,50 rad/s, ít vọt lố | Bộ chốt `(1,20; 1,50)` + lọc 80 ms + `yawScale=2,15`: MAE gốc `0,067 rad/s` (lọc `0,040`), vọt lố `49,8%`, chưa vào dải ±5% liên tục trong 3,5 s | **Đạt một phần** *(bám tốt giá trị TB, còn rung con lăn)* |
| Giữ hướng khi chạy thẳng | ≤ 3° trên 0,5 m | GAIN: `1,16°` (0,445 m); G+PI (n=3): **`0,74 ± 0,68°`** (0,203 m, RF2O) | **Đạt về góc** *(quãng ngắn hơn 0,5 m, chưa có thước)* |
| Dòng mỗi kênh driver & quá dòng | ≤ 1,0 A/kênh; chốt `STBY=LOW` khi `> 200 ms` | INA219 PWM 120: đỉnh TB **`0,37–0,42 A`** (max `0,45 A`/kênh), `V_M,min = 12,14 V`; chốt `OC1` ngắt đúng `200 ms` | **Đạt** |
| Quỹ đạo tổng hợp | Quãng 90–110%; lệch ngang ≤ 3 cm; góc ≤ 5°; dịch tâm ≤ 5 cm | Hình vuông 0,70 m (n=3): 97,9–113,4%, góc `1,55–2,11°`, khép kín `5,41 ± 2,06 cm`; quay 360° (n=6): `344,7 ± 9,1°` (lệch `−15,3°`), dịch tâm RF2O `31,6 ± 4,3 cm` | **Cải thiện rõ, chưa đạt toàn phần** *(dịch tâm khi quay & cạnh lùi 113,4%)* |

---

## 3. Các điểm cần đồng bộ trong file `.docx` trước khi nộp
1. **Phần cứng thực tế:** Cập nhật chân **PWMA bánh FR = GPIO5** (thay vì GPIO25 cũ bị kéo thấp SCL) và ghi chú module IMU trả `WHO_AM_I = 0x70` (MPU6500 tương thích thanh ghi MPU6050).
2. **Phương pháp đo kiểm chứng:** TN3 và TN5 đều sử dụng LiDAR RF2O + tích phân gyro MPU6050 (chưa đo thước dây độc lập) → đồng bộ lại Bảng 4.1, Mục 4.4, Mục 4.6 và Bảng 4.12 cho đúng thực tế.
3. **Đánh số Hình & Bảng:** Đồng bộ Mục lục Hình (4.3–4.7) với chú thích trong thân Chương 4 (4.4–4.8), và cập nhật Mục 4.8 + Chương 5 theo đúng kết quả mới.
4. **Cập nhật runtime Jetson (nếu chạy lại Nav2/gamepad sau này):** `~/mecanum_ros2_usb/mecanum_bridge.py` trên Jetson hiện vẫn là bản V2; bản V3 đã chạy thành công nằm riêng tại `~/thuc_nghiem/TN5_V3/bridge/` (chưa ghi đè bản gốc).
