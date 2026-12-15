# Thí nghiệm M01 & M02 — Quét bản đồ vòng kín (RF2O + SLAM Toolbox) và Định vị AMCL (`OmniMotionModel`)

Thực hiện ngày 15/12/2026 trên nguyên mẫu xe mecanum chạy firmware ESP32 V3 (`v3_highcap_fw`, 115200 baud, `READY,MECANUM_TWIST_V3`, GPIO5, PI giữ hướng `Kp=1,20; Ki=1,50`) và cầu nối tay cầm V3 (`--udp`, L1). Toàn bộ log cảm biến, rosbag SQLite3, cấu hình ROS 2 và **9 ảnh chụp màn hình RViz2** trên laptop đều được lưu trữ đầy đủ.

---

## 1. Kết quả M01 — Quét bản đồ vòng kín ($O \to A \to B \to G \to O$)

- **Bản đồ đã lưu:** `M01_mapping/map.yaml` + `map.pgm` (`200 × 205` ô, độ phân giải **`0,02 m/ô`**, `origin = [-1,74; -1,53; 0]`, vùng quét `4,00 × 4,10 m`).
- **Thông số lượt quét:** Thời lượng `150,0 s`, tổng chiều dài quỹ đạo **`9,45 m`**, vận tốc cực đại `0,73 m/s`.
- **Sai lệch khép vòng tại $O$** *(chưa trừ sai lệch đặt xe thực tại $O$ do chưa nhập số đo thước)*:

| Nguồn ước lượng | Δx (cm) | Δy (cm) | Sai lệch vị trí khép vòng (cm) | Sai lệch góc khép vòng (°) |
|---|---:|---:|---:|---:|
| **RF2O thuần** (`/odom_lidar`, 1017 mẫu) | +8,72 | −20,85 | **22,61** | **+7,17** |
| **SLAM Toolbox** (`map → base_link`, 1497 mẫu) | −4,58 | −4,61 | **6,49** | **+1,38** |

- **Hiệu quả khép vòng SLAM:** Giảm sai lệch vị trí khép vòng từ `22,61 cm` xuống **`6,49 cm`** (giảm `71,3%`) và giảm sai lệch góc từ `+7,17°` xuống **`+1,38°`** (giảm `80,8%`).
- **Kích thước 3 cặp tường đo trực tiếp trên bản đồ `map.pgm`** *(sẵn sàng đối chiếu khi bổ sung 3 số đo thước dây)*:
  - **D1** (bề rộng phòng theo trục X, dải `y ∈ [-0,2; 0,8] m`): **`3,80 m`** (`x = −1,65 → +2,15 m`)
  - **D2** (chiều dài phòng theo trục Y, dải `x ∈ [-0,8; 0,8] m`): **`3,48 m`** (`y = −1,46 → +2,02 m`)
  - **D3** (bề rộng phần phòng phía trên theo trục X, dải `y ∈ [1,0; 2,0] m`): **`3,82 m`** (`x = −1,65 → +2,17 m`)
- **Giám sát cảm biến tầng ESP32 trong M01 (`/mecanum/sensors`, 1696 mẫu):**
  - Điện áp nguồn 12 V trung bình `12,28 V`, dòng trung bình `70,7 mA`, dòng đỉnh `982 mA`, `|Ωz|_max = 1,68 rad/s`, **`fault = 0`** suốt toàn bộ lượt quét.

![M01 — Bản đồ và quỹ đạo khép vòng](figure_M01_map_and_loop.png)

---

## 2. Kết quả M02 — Định vị AMCL (`OmniMotionModel`) sau khi nạp lại bản đồ

- **Cấu hình:** Tắt SLAM Toolbox, nạp lại `map_M01_20261215/map.yaml` qua `nav2_map_server`, bật `nav2_amcl` với `robot_model_type: nav2_amcl::OmniMotionModel`, `min_particles = 300`, `max_particles = 1000`, `update_min_d = 0,05 m`, `update_min_a = 0,10 rad`, khởi tạo tại gốc $O = (0; 0; 0°)$.
- **Tổng hợp 7 mốc định vị (`O_init`, `M1–M5`, `O_return`):**

| Mốc | AMCL X (m) | AMCL Y (m) | AMCL Yaw (°) | Độ bất định đám hạt `σ_p` (cm) | `σ_ψ` (°) | RF2O (X; Y) (m) | Chênh AMCL − RF2O (cm / °) | Sai số so với gốc thực $O$ (`e_p` / `\|e_ψ\|`) | Ảnh RViz |
|---|---:|---:|---:|---:|---:|---|---:|---:|---|
| **O (khởi tạo)** | −0,002 | −0,000 | −0,91 | 0,95 | 0,37 | (−0,002; +0,001) | 0,13 cm / −0,10° | **`0,17 cm` / `0,91°`** | `M02_00_init_O_rviz.png` |
| **M1** | −0,985 | +0,402 | +1,34 | 11,55 | 4,84 | (−0,962; +0,461) | 6,34 cm / +1,69° | *Chưa có mốc thước* | `M02_01_M1_rviz.png` |
| **M2** | −0,047 | −0,968 | −2,62 | 9,73 | 3,43 | *(n/a)* | – | *Chưa có mốc thước* | `M02_02_M2_rviz.png` |
| **M3** | +1,281 | −0,507 | −0,68 | 8,57 | 3,73 | (+1,297; −0,478) | 3,35 cm / −1,11° | *Chưa có mốc thước* | `M02_03_M3_rviz.png` |
| **M4** | +1,595 | +1,979 | −4,61 | 8,51 | 3,17 | (+1,609; +2,002) | 2,66 cm / −2,32° | *Chưa có mốc thước* | `M02_04_M4_rviz.png` |
| **M5** | −0,333 | +1,555 | −94,27 | 10,35 | 4,53 | (−0,333; +1,424) | 13,12 cm / −6,13° | *Chưa có mốc thước* | `M02_05_M5_rviz.png` |
| **O (quay về)** | −0,049 | −0,037 | +1,99 | 9,59 | 3,79 | (+0,095; −0,095) | **15,50 cm / −8,64°** | **`6,10 cm` / `1,99°`** | `M02_06_return_O_rviz.png` |

- **Đánh giá M02:**
  - Tại hai mốc có tọa độ chuẩn thực $O = (0; 0; 0°)$ (`O_init` và `O_return` sau khi đi đủ 5 mốc quanh phòng):
    - Sai số vị trí $e_p$: TB **`3,14 cm`**, lớn nhất **`6,10 cm`** (đều nằm gọn dưới dung sai định vị `10 cm`, trong khi RF2O thuần trôi tới `13,43 cm` khi về $O$).
    - Sai số hướng $e_\psi$: TB **`1,45°`**, lớn nhất **`1,99°`** (đều nằm gọn dưới dung sai `5°`, trong khi RF2O thuần trôi tới `+10,63°`).
  - Trên toàn bộ 7/7 mốc, AMCL duy trì hội tụ ổn định (độ bất định đám hạt TB `σ_p = 8,47 cm`, max `11,55 cm`; `σ_ψ = 3,41°`, max `4,84°`), không bị nhảy mất định vị ở cả góc giàu đặc trưng (`M3`, `M4`) lẫn vùng giữa/đoạn tường dài (`M1`, `M5`), và hiệu chỉnh mạnh độ trôi RF2O tới `13,1–15,5 cm` và `6,1–8,6°`.
  - *Hạn chế ghi rõ:* Các mốc trung gian `M1–M5` chưa có tọa độ thước dây độc lập trên sàn nên chưa tính được sai số tuyệt đối $e_p, e_\psi$ riêng tại `M1–M5` (chỉ có $e_p, e_\psi$ tuyệt đối tại $O$ và chỉ số hội tụ đám hạt + mức hiệu chỉnh AMCL−RF2O tại tất cả 7 mốc).

![M02 — 7 mốc định vị AMCL trên bản đồ](figure_M02_amcl_checkpoints.png)

---

## 3. Danh mục ảnh chụp màn hình RViz2 trên laptop (`screenshots/`)
1. `M01_00_start_O.png` — Khởi đầu M01 tại gốc $O$
2. `M01_01_loop_closed_rviz.png` — Bản đồ M01 hoàn tất vòng kín tại $O$ trước khi lưu
3. `M02_00_init_O_rviz.png` — Nạp lại bản đồ M01, khởi tạo AMCL tại $O$
4. `M02_01_M1_rviz.png` → `M02_05_M5_rviz.png` — Định vị AMCL tại các mốc `M1` đến `M5`
5. `M02_06_return_O_rviz.png` — Định vị AMCL khi quay về gốc $O$
