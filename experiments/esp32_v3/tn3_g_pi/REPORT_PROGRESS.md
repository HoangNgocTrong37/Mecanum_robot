# TN3 bổ sung GAIN + PI (Hoàn tất 3/3 lượt)

Đã hoàn tất đủ 3/3 lượt hợp lệ (`GPI1`: `20261214_232108`, `GPI2`: `20261214_233905`, `GPI3`: `20261214_234050`).
Toàn bộ 3 lượt có `status=ok`, `fault=0`, `timeout=0`, thời gian phát lệnh `3,000–3,006 s`, đủ mẫu RF2O ở cả hai pha đứng yên (13–14 mẫu trong 2 s cuối mỗi pha), điện áp pin ổn định `12,26–12,27 V`.
Theo yêu cầu người dùng, sử dụng RF2O thay cho đo thước; **không có dữ liệu đối chiếu khoảng cách độc lập**.

## Bảng 4.7 (nguồn RF2O nhất quán, TB ± SD mẫu)

| Chế độ | n | Δx TB ± SD (m) | Δy TB ± SD (cm) | \|Δθ\| TB ± SD (°) |
|---|---:|---:|---:|---:|
| N | 3 | 0,4536 ± 0,0431 | +2,864 ± 7,560 | 9,419 ± 6,406 |
| G | 3 | 0,4445 ± 0,0848 | +2,016 ± 0,902 | 1,164 ± 0,264 |
| O | 3 | 0,7474 ± 0,0207 | +2,387 ± 2,177 | 2,339 ± 1,808 |
| G+PI | 3 | 0,2030 ± 0,1034 | +6,544 ± 1,827 | 0,740 ± 0,685 |

## Chi tiết từng lượt G+PI (RF2O)

| Lượt | Thư mục | Thời lượng (s) | Δx (m) | Δy (cm) | \|Δθ\| (°) | Khoảng cách thẳng (cm) | Dòng TB (mA) |
|---|---|---:|---:|---:|---:|---:|---:|
| GPI1 | `20261214_232108` | 3,006 | 0,3177 | +4,551 | 1,469 | 32,095 | 84 |
| GPI2 | `20261214_233905` | 3,005 | 0,1168 | +8,138 | 0,110 | 14,239 | 112 |
| GPI3 | `20261214_234050` | 3,000 | 0,1744 | +6,944 | 0,641 | 18,768 | 111 |

## Thiết lập và phương pháp tính

- Tất cả số liệu dùng native RF2O (N/G/O lấy từ rosbag TN3 gốc, không trộn TF `map` vào bảng).
- G+PI dùng PWM nền 50, `GAIN=(1,000; 0,933; 0,960; 0,985)`, `Kp=1,20`, `Ki=1,50`, lọc gyro bậc nhất 80 ms, hệ số xoay `2,15`.
- Chu trình mỗi lượt: đứng yên 3 s, gửi lệnh `F` nền +50 ở 20 Hz trong 3 s, gửi lệnh dừng 0 liên tục 5 s (2 s ngừng + 3 s đứng yên theo TN3 cũ). Tư thế trước/sau lấy trung bình 2 s cuối mỗi pha đứng yên.
- `Δy` giữ dấu (trái `+`, phải `−`); `|Δθ|` tính trị tuyệt đối từng lượt rồi lấy trung bình (`mean(|Δθ_i|)`); `SD` là độ lệch chuẩn mẫu (`n-1`). Mốc `G` gốc tính đủ là `1,1643°` (gần mốc báo cáo làm tròn `1,17°`).

## Nhận xét và hạn chế

- **Góc lệch hướng `|Δθ|`:** Trung bình `G+PI` đạt `0,740°`, thấp hơn `G` (`1,164°`) và giảm mạnh so với `N` (`9,419°`). Tuy nhiên độ tán xạ giữa 3 lượt khá lớn (`SD = 0,685°`, biên độ `0,110°–1,469°`) với cỡ mẫu nhỏ `n = 3`, nên chưa đủ cơ sở khẳng định vượt trội thống kê rõ rệt so với `G`.
- **Quãng đường `Δx` và lệch ngang `Δy`:** `G+PI` đi ngắn hơn nhiều so với `G` (`0,203 m` so với `0,445 m`) và bị trôi ngang sang trái lớn hơn (`+6,544 cm` so với `+2,016 cm`), đặc biệt ở `GPI2` và `GPI3` (dòng tiêu thụ trung bình tăng lên `111–112 mA` so với `84 mA` ở `GPI1`, quỹ đạo đầu lệch ngang mạnh ở mức PWM thấp 50 gần ngưỡng ma sát tĩnh của bánh mecanum). Toàn bộ 3 lượt đều được giữ nguyên theo đúng quy trình thực nghiệm.
- **Giới hạn đối chiếu:**
  1. Không có số đo thước đối chiếu độc lập (người dùng bỏ đo thước, chỉ dùng RF2O).
  2. Bộ PI hiện chỉ điều khiển vận tốc góc `Ωz* = 0`, chưa có vòng giữ góc tuyệt đối và không điều khiển sai số ngang `y`.
  3. Bộ đo `G+PI` chạy khác ngày, khác nền sàn/điều kiện ma sát và trên firmware v3 (khác firmware v2 của bộ TN3 gốc), ảnh hưởng trực tiếp tới so sánh `Δx` và `Δy`.

![Quỹ đạo RF2O](figure_4_3.png)
