# Mecanum Robot — Bộ cài & Hướng dẫn sử dụng cho laptop mới (`delivery/customer-setup`)

Nhánh này chứa **bộ mã nguồn bản hoàn chỉnh V3** (ESP32 `FW_V3_HIGHCAP_PWM180`, Jetson Nav2 + chỉnh đích đa hướng mecanum `(vx, vy, wz)` + khóa vật cản 4 hướng + heartbeat UDP 20 Hz, và giao diện RViz **Điều khiển robot** tinh gọn) cùng gói tải sẵn `release/mecanum-robot.tar.gz` để cài trên **máy laptop Ubuntu mới chưa có ROS 2 hay RViz**.

> **Lưu ý bảo mật (kho GitHub công khai):** Mật khẩu Wi-Fi riêng của xe (`Mecanum-Robot`) và khóa SSH riêng **không** nằm trên kho công khai. Khi bàn giao, nhận kèm file `network.json` *(chứa đúng mật khẩu Wi-Fi của xe)* hoặc dùng bản `mecanum-robot.tar.gz` offline do người bàn giao cấp trực tiếp. Xem file mẫu tại [`laptop/robot_network_credentials.example.json`](laptop/robot_network_credentials.example.json).

---
## PHẦN A — Cài đặt lần đầu trên laptop Ubuntu mới (chưa có ROS 2 / RViz)

- **Hệ điều hành hỗ trợ:** **Ubuntu 24.04** *(tự cài ROS 2 Jazzy)* hoặc **Ubuntu 22.04** *(tự cài ROS 2 Humble)*.
- **Hoạt động tốt trên laptop chỉ có 1 card Wi-Fi duy nhất** *(cài ROS 2 khi có Wi-Fi Internet trước, sau đó mới chuyển card Wi-Fi sang phát hotspot cho xe)*.

### Bước A1 — Tải bộ cài về laptop mới (chọn 1 trong 2 cách)

- **Cách 1 — Tải nhanh bằng Git (khi máy đang có Internet):**
  ```bash
  sudo apt update && sudo apt install -y git
  git clone -b delivery/customer-setup --single-branch https://github.com/HoangNgocTrong37/Mecanum_robot.git ~/Mecanum_robot
  cd ~/Mecanum_robot
  ```
- **Cách 2 — Tải file nén [`release/mecanum-robot.tar.gz`](release/mecanum-robot.tar.gz)** (hoặc dùng bản `mecanum-robot.tar.gz` có sẵn mật khẩu Wi-Fi do người bàn giao đưa trực tiếp qua USB) vào `~/Downloads/`:
  ```bash
  cd ~
  tar -xzf ~/Downloads/mecanum-robot.tar.gz
  cd ~/Mecanum_robot
  ```

### Bước A2 — Cài trọn bộ ROS 2, RViz2 và bảng Điều khiển robot (khi đang có Wi-Fi Internet)
```bash
cd ~/Mecanum_robot
bash laptop/install_laptop.sh --deps-only
```
- Nhập mật khẩu `sudo` của laptop khi được hỏi *(không gõ `sudo` trước lệnh)*.
- Script tự thêm kho ROS 2 chính thức, cài `rviz2`, `colcon`, `python3-dbus`, `joystick`, biên dịch plugin **Điều khiển robot** và tạo sẵn 2 biểu tượng **`Wi-Fi Mecanum`** & **`Mecanum Robot`** ngoài Desktop và trong Menu ứng dụng.

### Bước A3 — Cố định Hotspot `Mecanum-Robot` (ưu tiên cao nhất 999)
- **Nếu tải từ GitHub (chưa có file mật khẩu trong gói):** đặt file `network.json` được bàn giao vào `~/Mecanum_robot/laptop/robot_network_credentials.json` (hoặc tạo từ [`laptop/robot_network_credentials.example.json`](laptop/robot_network_credentials.example.json) rồi điền mật khẩu Wi-Fi xe).
- Chạy lệnh tạo và bật hotspot *(tự nhận diện card Wi-Fi của máy mới, đặt `autoconnect=yes`, `priority=999`, IP cố định `192.168.50.1/24`)*:
  ```bash
  /usr/bin/python3 ~/Mecanum_robot/laptop/configure_hotspot.py --start
  ```
  *(Trên máy 1 card Wi-Fi, máy sẽ tạm chuyển từ Wi-Fi Internet sang phát mạng riêng `Mecanum-Robot`.)*

### Bước A4 — Bật nguồn xe & ghép khóa SSH 1 lần duy nhất
1. Đảm bảo dây USB **LiDAR** và **ESP32** cắm đúng 2 ổ đã đánh dấu trên Jetson (`/dev/robot_lidar`, `/dev/robot_esp32`).
2. Bật nguồn **Jetson + công tắc động cơ 12V + LiDAR**, đợi **~40 giây** để Jetson tự nối vào hotspot ở IP **`192.168.50.2`**.
3. Kiểm tra kết nối và ghép khóa SSH *(nhập mật khẩu tài khoản `trong` trên Jetson 1 lần; gõ `yes` nếu hỏi xác nhận host key)*:
   ```bash
   ping -c 3 192.168.50.2
   bash ~/Mecanum_robot/laptop/install_laptop.sh --pair
   ```

→ **Xong cài đặt ban đầu!** Từ lần sau không cần chạy lại Phần A nữa.

---
## PHẦN B — Quy trình vận hành hằng ngày (từ bật xe đến khi xe tự chạy)

### Bước B1 — Bật hệ thống & mở RViz
1. Cắm/ghép **tay cầm** vào laptop bằng USB hoặc Bluetooth *(nếu cần quét bản đồ mới hoặc lái tay)*.
2. Bật nguồn xe (**Jetson + nguồn động cơ 12V + LiDAR**), đợi **~40 giây** để Jetson tự nối vào `192.168.50.2`.
3. Nếu hotspot laptop chưa bật: nhấp đúp **`Wi-Fi Mecanum`** ngoài Desktop *(hoặc `bash ~/Mecanum_robot/laptop/robot_network.sh on`)*.
4. Nhấp đúp **`Mecanum Robot`** ngoài Desktop *(hoặc `bash ~/Mecanum_robot/laptop/robot_rviz.sh`)*.
   - Kiểm tra dòng trạng thái trên cùng: **`Jetson ✓ | LiDAR ✓ | ESP32 ✓`** (và **`Tay cầm ✓`** khi đã cắm tay cầm).
   - Hệ thống tự động nạp sẵn bản đồ gần nhất kèm vị trí xe đã lưu.

> **Lưu ý khi bật nguội xe:** Nếu `LiDAR ✓` nhưng chưa hiện trục đỏ/xanh vị trí xe hoặc `Tạo bản đồ mới` báo LiDAR không phản hồi (sụt áp UART lúc Jetson khởi động), rút dây USB LiDAR ra `1–2 giây` rồi cắm lại đúng ổ cũ, sau đó bấm **`Tạo bản đồ mới`** hoặc mở lại **`Mecanum Robot`**.

### Bước B2 — Quét & lưu bản đồ mới (khi ở phòng mới hoặc muốn vẽ lại bản đồ)
1. Đặt xe ở vị trí xuất phát thoáng.
2. Bấm **`Tạo bản đồ mới`** → đợi ~4–6 giây báo **`Đã có bản đồ mới`**.
3. Bấm **`Bật tay cầm`** → đợi báo **`Đã kết nối`** → thả **L1** một nhịp khi hai cần ở giữa, sau đó **giữ L1 + gạt cần** lái chậm vòng quanh khu vực cần quét *(thả L1 để dừng ngay)*.
4. Khi tường và góc phòng đã khớp kín, cho xe đứng yên rồi bấm lần lượt:
   - **`Tắt tay cầm`**
   - **`Lưu bản đồ`** → nhập tên → đợi báo **`Đã lưu`** *(tự động lưu luôn vị trí & hướng hiện tại của xe)*
   - **`Kết thúc phiên quét`** → tự chuyển sang định vị **AMCL + Nav2** với bản đồ vừa lưu.

*(Nếu xe vẫn đang ở đúng vị trí trên bản đồ đã lưu và đã báo **`Có định vị`**, bỏ qua Bước B2 và sang thẳng Bước B3.)*

### Bước B3 — Chọn 1 hoặc nhiều điểm đích và cho xe tự chạy
Giao diện mặc định ở chế độ **chọn danh sách điểm theo thứ tự** (chọn 1 điểm chạy 1 điểm; chọn nhiều điểm chạy nối tiếp theo thứ tự, tối đa 50 điểm):

1. Đảm bảo dòng tóm tắt báo **`Có định vị`**.
2. Bấm **`2D Goal Pose`** trên thanh công cụ trên cùng của RViz → nhấn giữ tại điểm đích *(cách tường/vật cản `>= 30 cm`)*, **kéo mũi tên theo hướng muốn đầu xe quay về khi tới điểm đó**, rồi thả chuột.
3. Để chạy nhiều điểm, tiếp tục dùng **`2D Goal Pose`** đặt điểm `2`, `3`, `4`… *(có thể sửa bằng **`Xóa điểm cuối`** hoặc **`Xóa tuyến`**)*.
4. Khi đường xanh xem trước hiện lên và báo **`Đã có đường | Có định vị`**, bấm **`Bắt đầu chạy tuyến`** *(không cần giữ tay cầm/L1)*.
   - Xe tự bám tuyến, tự tránh vật cản và tự chuyển sang **chỉnh đích đa hướng `(vx, vy, wz)`** trong bán kính `22 cm` quanh mỗi điểm để vào đúng tọa độ và hướng mũi tên.

### Bước B4 — Dừng khẩn cấp & kết thúc phiên làm việc
- **Dừng ngay lập tức:** bấm **`Dừng xe`** trên bảng điều khiển.
- **Kết thúc:** đóng cửa sổ RViz → tắt nguồn xe → nếu muốn trả Wi-Fi laptop về mạng Internet thường:
  ```bash
  bash ~/Mecanum_robot/laptop/robot_network.sh off
  ```

---
## PHẦN C — Tài liệu chi tiết kèm theo trong nhánh
- Hướng dẫn cài máy Linux mới chi tiết: [`docs/LAPTOP_LINUX_VI.md`](docs/LAPTOP_LINUX_VI.md)
- Hướng dẫn vận hành RViz & xử lý sự cố: [`docs/OPERATE_VI.md`](docs/OPERATE_VI.md)
- Tài liệu mạng riêng laptop–Jetson: [`docs/delivery/NETWORK_VI.md`](docs/delivery/NETWORK_VI.md)
- Bảng nghiệm thu & thông số vận hành: [`docs/delivery/ACCEPTANCE_VI.md`](docs/delivery/ACCEPTANCE_VI.md)
- Gói tải trực tiếp sạch (không chứa mật khẩu Wi-Fi): [`release/mecanum-robot.tar.gz`](release/mecanum-robot.tar.gz) & [`release/mecanum-robot.tar.gz.sha256`](release/mecanum-robot.tar.gz.sha256)
