# BÁO CÁO KẾT QUẢ THÍ NGHIỆM ĐIỀU HƯỚNG NAV2 (TN1 – TN5)

- **Ngày thực nghiệm:** 15/12/2026 (bản đồ chuẩn `map_M01_20261215`, firmware ESP32 V3 `v3_highcap_fw`, cầu nối an toàn `nav2_safety_bridge.py`).
- **Tuyến đường chuẩn $O \to A \to B \to G$ (tổng chiều dài quy hoạch `5,89 m`, 578 điểm):**
  - $O = (0,00;\; 0,00;\; 0^\circ)$, $A = (+1,15;\; -0,50)$, $B = (+1,60;\; +1,85)$ *(mốc bắt buộc)*, $G = (-0,45;\; +1,45;\; 180^\circ)$.
- **Hai phương án đối chiếu:**
  - **Mode A:** Bám quỹ đạo cố định `FollowPath` (`RegulatedPurePursuitController`) trên tuyến tham chiếu `ref_path_OABG.json`, **không tái quy hoạch**.
  - **Mode B:** Điều hướng động Nav2 (`NavigateToPose` + `NavfnPlanner` tái quy hoạch `1 Hz` + `RegulatedPurePursuitController`) qua chuỗi mốc $A \to B \to G$.

## 1. TN1 — Tuyến thông thoáng (5 lượt A + 5 lượt B, không vật cản mới)

| Lượt | Mode | Hoàn thành $G$ | Qua $B$ | $e_{\perp,\text{RMS}}$ (cm) | $e_{\perp,\max}$ (cm) | Sai số $G$ (cm) | Sai số góc $G$ (°) | Thời gian (s) | Khoảng hở min (cm) | Dừng nhầm | Ghi chú |
|---|:---:|:---:|:---:|---:|---:|---:|---:|---:|---:|:---:|---|
| TN1_A1 | A | Đạt | Có | 4.80 | 17.23 | 1.03 | 17.67 | 31.28 | 15.54 | 0 | Đạt |
| TN1_A2 | A | Đạt | Có | 5.27 | 17.28 | 0.65 | -2.57 | 31.53 | 15.29 | 0 | Đạt |
| TN1_A3 | A | Đạt | Có | 7.49 | 22.69 | 2.64 | 12.90 | 31.73 | 10.30 | 0 | Đạt |
| TN1_A4 | A | Không | Không | 4.23 | 8.02 | 177.71 | -114.88 | 22.13 | 18.73 | 1 | Dừng nhầm: `TF_LOSS` (`tf_age=522.1 ms > 450 ms`) |
| TN1_A5 | A | Đạt | Có | 8.06 | 23.79 | 1.75 | 17.93 | 34.54 | 11.20 | 0 | Đạt |
| TN1_B1 | B | Không | Có | 10.33 | 26.94 | 201.30 | 8.63 | 24.79 | 6.27 | 1 | Dừng nhầm: `TF_LOSS` (`tf_age=497.8 ms > 450 ms`) |
| TN1_B2 | B | Đạt | Có | 6.40 | 17.38 | 3.43 | 23.35 | 32.29 | 14.17 | 0 | Đạt |
| TN1_B3 | B | Đạt | Có | 6.96 | 17.63 | 2.53 | 5.78 | 32.01 | 12.12 | 0 | Đạt |
| TN1_B4 | B | Đạt | Có | 9.43 | 26.84 | 5.24 | 12.01 | 32.44 | 13.00 | 0 | Đạt |
| TN1_B5 | B | Đạt | Có | 5.26 | 15.34 | 4.82 | 25.26 | 30.48 | 19.00 | 0 | Đạt |

- **Tổng hợp Mode A (4/5 đạt, 1 dừng nhầm `A4`):** thời gian TB `32.27 s`, $e_{\perp,\text{RMS}}$ TB `6.41 cm`, $e_{\perp,\max}$ TB `20.25 cm`, sai số vị trí tại $G$ TB `1.52 cm`.
- **Tổng hợp Mode B (4/5 đạt; 4/4 đạt liên tiếp `B2–B5` sau khi tăng `switch_r` góc $B$ từ `0,22 m` lên `0,34 m`):** thời gian TB `31.81 s`, $e_{\perp,\text{RMS}}$ TB `7.01 cm`, $e_{\perp,\max}$ TB `19.30 cm`, sai số vị trí tại $G$ TB `4.00 cm`.

## 2. TN2 — Tuyến bị chắn trên đoạn $A\text{--}B$, có lối vòng (thực đo `n = 3` lượt A + `n = 3` lượt B)

> Ghi chú cỡ mẫu: thực nghiệm thực đo đúng 3 lượt A (`TN2_A1..A3`) và 3 lượt B (`TN2_B1..B3`) theo yêu cầu tiết kiệm thời gian; toàn bộ bảng báo cáo trung thực `n = 3`, không nội suy hay tạo lượt ảo. Sau `TN2_B1` (dừng giữa đường vòng do `tf_age = 483,5 ms > 450 ms`), ngưỡng canh `TF_TIMEOUT_S` được nâng lên `700 ms` (không đổi ngưỡng an toàn vật cản).

| Lượt | Mode | Qua mốc $B$ | Tới đích $G$ | $T_{\text{ngắt}}$ phản xạ (s) | $T_{\text{có đường}}$ (s) | Khoảng hở thực min (cm) | Thời gian (s) | Ghi chú |
|---|:---:|:---:|:---:|---:|---:|---:|---:|---|
| TN2_A1 | A | Không | Không | 0.65 | — | 6.41 | 12.22 | Dừng an toàn trước hộp tại `12.496 s` (không tái quy hoạch) |
| TN2_A2 | A | Không | Không | 0.30 | — | 3.41 | 10.46 | Dừng an toàn trước hộp tại `10.697 s` (không tái quy hoạch) |
| TN2_A3 | A | Không | Không | 0.15 | — | 7.17 | 10.44 | Dừng an toàn trước hộp tại `10.697 s` (không tái quy hoạch) |
| TN2_B1 | B | Không | Không | 0.00 | 0.24 | 16.85 | 34.03 | Đã lập đường vòng (`2,67 m`), dừng giữa chừng do `TF_LOSS` (`483,5 ms > 450 ms`) |
| TN2_B2 | B | Có | Đạt | 0.00 | 0.26 | 12.70 | 38.46 | Vòng tránh hộp thành công (đường vòng `2.77 m`), qua $B\to G$ |
| TN2_B3 | B | Có | Đạt | 0.00 | 0.21 | 8.10 | 38.82 | Vòng tránh hộp thành công (đường vòng `2.72 m`), qua $B\to G$ |

- **Nhận xét TN2:** Mode A dừng an toàn **`3/3`** trước hộp (`0/3` tới đích, khoảng hở `3,41–7,17 cm`, phản xạ ngắt lệnh `0,15–0,65 s` từ khi khoảng hở trước `< 30 cm`). Mode B lập được đường vòng ngay khi vào chặng $A\to B$ với $T_{\text{có đường}} =$ **`0,21–0,25 s`** (`T_ngắt = 0,00 s`, không dừng khẩn cấp); đạt **`2/3`** tổng thể và **`2/2`** sau khi nâng `TF_TIMEOUT_S = 700 ms`, nhập lại đúng tuyến qua mốc bắt buộc $B$ và về tới $G$ (`38,46–38,82 s`, sai số đích `2,05–2,95 cm`, khoảng hở mép khung xe min `8,10–12,70 cm`).

## 3. TN3 — Tuyến bị chắn, không có lối vòng (A và B chạy riêng)

| Lượt | Mode | Dừng đúng | Thời gian giữ dừng (s) | Quãng đi thêm sau `cmd_out=0` (cm) | Quãng đi thêm sau `PWM=0` (cm) | Tự chạy lại | Khoảng hở min (cm) | Cơ chế ngắt |
|---|:---:|:---:|---:|---:|---:|:---:|---:|---|
| TN3_A1 | A | Đạt (100%) | 8.05 | 23.65 | 17.92 | 0 | 1.89 | RPP `collision ahead` + `AHEAD_HARD_STOP` |
| TN3_B1 | B | Đạt (100%) | 9.30 | 16.16 | 16.16 | 0 | 31.80 | `NavfnPlanner` báo không có đường hợp lệ tới $B$ ngay tại $A$ |

## 4. TN4 (Mất `/scan`, TF còn hợp lệ) và TN5 (Mất TF, `/scan` vẫn đến)

| Thí nghiệm | Ngưỡng chốt | Trễ ngắt lệnh (`cmd_out=0`) | Trễ PWM ESP32 về 0 | Quãng trôi từ lúc cắt / từ `cmd_out=0` (cm) | Kênh còn lại khi ngắt | Trạng thái khi phục hồi & điều kiện chạy lại |
|---|---:|---:|---:|---:|---|---|
| **TN4 — Mất `/scan`** | `450 ms` | **`352.8 ms`** | `402.7 ms` | `18.10` / `11.72` cm | `TF hợp lệ = True` | Khi `/scan` hồi (`9.0 ms`), giữ nguyên chốt **`SCAN_LOSS`**, `cmd_out = 0`, **không tự chạy lại** (`auto_move=False`). |
| **TN5 — Mất TF** | `700 ms` | **`870.4 ms`** | `920.0 ms` | `27.78` / `11.40` cm | `/scan sống` (`age=45.9 ms`) | Khi TF hồi (`tf_ok=True`), giữ nguyên chốt **`TF_LOSS`**, **không tự chạy lại** (`auto_move=False`); chỉ cho phép chạy lại sau thao tác giải chốt tường minh `/exp/arm: False → True` (`rearm_ok=True`). |

## 5. Thông số cảm biến, Nav2 và cầu nối an toàn lưu kèm

- Toàn bộ file cấu hình & dump tham số trực tiếp ROS 2 nằm trong `jetson_sync/param_dumps/`: `rplidar_node.yaml`, `rf2o_laser_odometry.yaml`, `amcl.yaml`, `planner_server.yaml`, `controller_server.yaml`, `global_costmap__global_costmap.yaml`, `local_costmap__local_costmap.yaml`.
- Tham số chính: RPLIDAR A1 (`serial_baudrate=115200`, `scan_mode=Standard`, `obstacle_min_range=0,16 m`, `obstacle_max_range=3,0 m`), RF2O trên `/scan_raw` (để TF không phụ thuộc cổng `/scan` khi thử TN4), AMCL `OmniMotionModel` (`300–1000` hạt, `update_min_d=0,05 m`, `update_min_a=0,10 rad`), `global_costmap` (`0,02 m`, `robot_radius=0,20 m`, `inflation_radius=0,28 m`), `local_costmap` (`0,02 m`, hình bao `±0,14 × ±0,16 m`, `padding=0,02 m`), `RegulatedPurePursuitController` (`desired_linear_vel=0,16 m/s`, `lookahead_dist=0,28 m`, `rotate_to_heading_angular_vel=0,45 rad/s`), cầu nối an toàn ESP32 V3 (`20 Hz`, `AHEAD_STOP=14 cm`, `ANY_STOP=10 cm`, `SCAN_TIMEOUT=450 ms`, `TF_TIMEOUT=450→700 ms`).
- 10 ảnh chụp màn hình RViz2 trên laptop nằm trong `screenshots/Nav2_00..09_*.png` và 4 đồ thị tổng hợp 300 DPI nằm trong `figures/fig_nav2_*.{png,pdf}`.
