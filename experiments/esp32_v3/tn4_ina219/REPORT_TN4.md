# TN4 (làm lại) — Ramp 500 PWM/s, đo dòng thực tế INA219 và chốt bảo vệ quá dòng

Thực hiện ngày 15/12/2026 trên hành lang phẳng, `PWM = 120` (`D = 120/255 ≈ 0,471`), ramp đồng bộ `500 PWM/s`, bù `GAIN = (1,000; 0,933; 0,960; 0,985)`, đo INA219 (shunt `R100 = 0,1 Ω`) chu kỳ `10 ms` (100 Hz) kèm gói phản hồi `T` (20 Hz). Toàn bộ 9 lượt đo (`A1–A3`, `B1–B3`, `C1–C3`) và 1 lượt thử chốt quá dòng (`OC1`) đều đạt `status=ok`, không lỗi cảm biến.

Công thức quy đổi dòng trung bình mỗi kênh driver từ dòng nguồn 12 V (`I_VM`):

$$I_{\text{kênh}} \approx \frac{I_{\text{VM}} - I_{\text{nghỉ}}}{4D}, \quad D = \frac{120}{255} \approx 0{,}471$$

## 1. Tổng hợp dòng – áp đo thực tế INA219 (3 lượt/phép thử)

| Phép thử | n | `I_nghỉ` TB (mA) | `I_VM` xác lập TB ± SD (mA) | `I_VM,max` TB ± SD (mA) | `I_VM,max` cực đại (mA) | `V_M,min` (V) | `I_kênh` xác lập TB (A) | `I_kênh,max` TB ± SD (A) | `I_kênh,max` cực đại (A) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **A. Tiến 1,5 s – dừng** | 3 | 0,0 | 237,6 ± 3,3 | 693,7 ± 7,6 | 702 | 12,164 | 0,126 | 0,369 ± 0,004 | 0,373 |
| **B. Tiến 1 s – đảo lùi 1 s – dừng** | 3 | 0,0 | 321,7 ± 7,7 | 724,3 ± 22,5 | 746 | 12,160 | 0,171 | 0,385 ± 0,012 | 0,396 |
| **C. Dịch trái 1,5 s – dừng** | 3 | 0,0 | 393,8 ± 6,3 | 793,7 ± 76,4 | 846 | 12,144 | 0,209 | 0,422 ± 0,041 | 0,449 |

*Lưu ý gói T (20 Hz) so với gói I (100 Hz):* do tần số lấy mẫu gói `T` là 20 Hz (50 ms/mẫu), đỉnh ghi trong gói `T` hơi thấp hơn đỉnh 100 Hz (`A: 614,7 mA / 0,327 A`; `B: 692,7 mA / 0,368 A`; `C: 750,0 mA / 0,398 A`). Bảng trên dùng giá trị 100 Hz để không bỏ sót đỉnh dòng thật.

## 2. Điền cột đo thực tế Bảng 4.9 (PWM 120)

| Tình huống | Đại lượng | Đo, có ramp | Mô hình, có ramp | Mô hình, không ramp |
|---|---|---:|---:|---:|
| **Khởi động `0 → 120`** | Gia tốc lớn nhất | 1,55 m/s² *(TN4 gốc)* | 1,90 m/s² | 2,76 m/s² |
| | **Dòng lớn nhất mỗi động cơ** | **0,37 A** *(TB 0,369 A; max 0,373 A; INA219)* | 0,45 A | 0,58 A |
| **Đảo chiều `120 → −120`** | Gia tốc lớn nhất | 2,60 m/s² *(TN4 gốc)* | 2,73 m/s² | 7,58 m/s² |
| | **Dòng lớn nhất mỗi động cơ** | **0,38 A** *(TB 0,385 A; max 0,396 A; INA219)* | 0,45 A | 1,00 A |

- **Bổ sung dịch trái (C):** dòng đỉnh mỗi kênh lớn nhất trong cả ba phép thử là **0,42 A** trung bình (**0,45 A** cực đại ở `C3`, `I_VM,max = 846 mA`, `V_M,min = 12,144 V`).
- **Ramp xác nhận trong gói T (50 ms/mẫu, lượt A1):** `23 → 48 → 73 → 98 → 120`, đúng độ dốc `25 PWM / 50 ms = 500 PWM/s`.
- **Sụt áp nguồn 12 V:** từ `12,296 V` không tải xuống thấp nhất `12,144 V` (`ΔV_max = 0,152 V`, ổn áp XL4016 giữ áp rất tốt).

## 3. Chốt chỉ tiêu dòng ở Bảng 4.11

| Chỉ tiêu | Ngưỡng | Kết quả đo thực tế (INA219) | Đánh giá |
|---|---|---|---|
| **Dòng mỗi kênh driver** | `≤ 1,0 A` | Khởi động A: TB `0,37 A` (max `0,37 A`); đảo chiều B: TB `0,38 A` (max `0,40 A`); dịch trái C: TB `0,42 A` (max `0,45 A`); xác lập `0,13–0,21 A`; `V_M,min = 12,14 V` | **Đạt** *(dự trữ lớn so với ngưỡng `1,0 A`/kênh và định mức `1,2 A` liên tục của TB6612FNG)* |

## 4. Kết quả phép thử chốt bảo vệ quá dòng (`OC1_20261215_001142`)

- **Thiết lập:** Hạ tạm ngưỡng bảo vệ `I_max = 0,35 A` (`350 mA`), thời gian duy trì `> 200 ms`, chạy dịch trái ở `PWM 120` (lý do chọn `0,35 A` thay vì `0,60 A`: trên sàn phẳng không tải, dòng nguồn `I_VM` chỉ vượt `0,60 A` thoáng qua ~`110–140 ms`, trong khi dòng xác lập dịch trái ~`0,39 A` nên `0,35 A` kích hoạt chắc chắn mà không cần giữ cản cơ học).
- **Diễn biến từ log `serial.csv` (100 Hz):**
  - Bắt đầu vượt ngưỡng `≥ 350 mA`: `ms = 4825` (`t = 1,702 s`), dòng đỉnh trước khi ngắt `686 mA`, `V_M,min = 12,160 V`.
  - Đúng sau **`200 ms`** liên tục (`ms = 5025`, `t = 1,912 s`, `oc_ms = 200`): ESP32 tự kích hoạt chốt lỗi **`fault = 2 (OVERCURRENT)`**, kéo **`STBY = LOW (0)`**, đặt ramp và PWM 4 bánh về `0,0,0,0`.
  - Phía Jetson phát hiện `fault = 2` và chuyển sang giữ lệnh `P,seq,0,0,0,0` liên tục suốt pha `latched_hold_zero` (`54/54` gói TX đều bằng `0`; `100%` gói `I`/`T` xác nhận `STBY = 0`, `fault = 2`, `PWM = 0,0,0,0`) cho đến khi reset.

## 5. Hình minh họa

- Hình 4.5 / 4.6 (có chồng đường dòng đo thực INA219 lên panel b): `figure_4_5_tn4.png` / `figure_4_5_tn4.pdf`
- Chi tiết dòng `I_VM` cho A/B/C và diễn biến chốt quá dòng `OC1`: `figure_tn4_ina219_oc.png` / `figure_tn4_ina219_oc.pdf`

![Hình 4.5 đối chiếu INA219](figure_4_5_tn4.png)
![Chi tiết INA219 và chốt quá dòng OC1](figure_tn4_ina219_oc.png)
