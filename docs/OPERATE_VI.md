# Vận hành xe bằng RViz

Sau khi cài lần đầu theo [hướng dẫn laptop Linux](LAPTOP_LINUX_VI.md), mỗi phiên
chỉ cần bật xe và mở **Mecanum Robot** trên màn hình hoặc trong menu ứng dụng.
Ứng dụng tự bật hotspot đã cấu hình rồi mở bảng **Điều khiển robot** trong RViz.
Không cần tự SSH để mở LiDAR, SLAM hay Nav2.

## Bật hệ thống

> **Lưu ý:** Mặc định sau khi khởi động lại laptop, chế độ phát Wi-Fi hotspot **không tự bật** (`wlp3s0` thường tự nối vào Wi-Fi thường). Cần bật hotspot trước khi mở RViz hoặc dùng `ssh mecanum-jetson`.

1. **Bật Wi-Fi Hotspot trên laptop (`192.168.50.1`):**
   - Nhấp đúp biểu tượng **`Wi-Fi Mecanum`** ngoài Desktop (hoặc Menu ứng dụng), **hoặc** chạy lệnh terminal:
     ```bash
     bash ~/Mecanum_robot/laptop/robot_network.sh on
     ```
   - Kiểm tra nhanh trạng thái (`wlp3s0 ... Mecanum-Hotspot`):
     ```bash
     bash ~/Mecanum_robot/laptop/robot_network.sh status
     ```
2. **Bật nguồn xe:** Giữ LiDAR và ESP32 cắm đúng 2 ổ USB đã đánh dấu (`/dev/robot_lidar`, `/dev/robot_esp32`). Bật nguồn Jetson, LiDAR và động cơ; đợi ~`30–45 giây` để Jetson tự kết nối vào mạng `Mecanum-Robot` (`192.168.50.2`).
3. **Kết nối tay cầm** (nếu cần lái tay quét bản đồ) vào laptop bằng USB hoặc Bluetooth. *(USB Wi-Fi `Mecanum-Uplink` chỉ dùng khi cần Internet song song; không bắt buộc để lái xe.)*
4. **Mở RViz:** Nhấp đúp biểu tượng **`Mecanum Robot`** ngoài Desktop (hoặc chạy `bash ~/Mecanum_robot/laptop/robot_rviz.sh`). Dòng trên cùng hiển thị `Jetson ✓ | LiDAR ✓ | ESP32 ✓ | Tay cầm ✓`.
   *(Trạng thái tay cầm chỉ xác nhận đã nhận thiết bị; vẫn cần bấm **Bật tay cầm** để bắt tay ESP32.)*

Khi kết thúc phiên làm việc và muốn tắt hotspot để trả Wi-Fi laptop về mạng Internet thường:
```bash
bash ~/Mecanum_robot/laptop/robot_network.sh off
```

## Quét bản đồ mới

1. Dừng tuyến, tắt tay cầm nếu đang bật. Đặt xe tại vị trí bắt đầu dễ nhận biết.
2. Bấm **Tạo bản đồ mới**. Chức năng này tự dừng phiên LiDAR/Nav2 cũ và khởi động
   phiên LiDAR + RF2O + SLAM mới. Đợi thông báo **Đã có bản đồ mới**.
3. Bấm **Bật tay cầm**. Khi báo đã kết nối, để hai cần ở giữa, thả L1 một lần;
   sau đó giữ L1 và di chuyển cần để lái. Thả L1 để dừng.
4. Đi chậm quanh vùng cần quét, tránh xoay gấp. Kiểm tra tường và góc phòng có khớp.
5. Khi xe đứng yên, bấm **Tắt tay cầm**, rồi **Lưu bản đồ**, nhập tên và đợi báo lưu xong.
6. Bấm **Kết thúc phiên quét** để chuyển sang định vị/Nav2 với bản đồ vừa lưu.

Bản đồ lưu trên Jetson trong `~/lidar_test/rviz_maps/<tên_ngày_giờ>/map.yaml`
và `map.pgm`. Độ phân giải cấu hình SLAM hiện tại là 0,02 m/ô.

## Dùng bản đồ vừa mở sẵn

Khi mở **Mecanum Robot**, hệ thống tự nạp bản đồ gần nhất đã lưu kèm đúng vị trí
và hướng xe đã ghi lại ở lần lưu bản đồ đó (`initial_pose`).

1. Đợi bản đồ và trục đỏ/xanh vị trí xe xuất hiện, dòng tóm tắt báo **Có định vị**.
2. Nếu bạn vừa nhấc/di chuyển xe sang vị trí khác hẳn lúc lưu bản đồ, nên đặt xe
   lại vị trí cũ hoặc bấm **Tạo bản đồ mới** để quét và lưu lại nhanh (nhằm tránh
   lệch định vị ban đầu).

## Chọn 1 điểm hoặc nhiều điểm và cho xe chạy

Giao diện luôn mặc định ở chế độ **chọn danh sách điểm theo thứ tự** (chọn 1 điểm
xe chạy 1 điểm; chọn 2, 3… điểm xe chạy lần lượt qua từng điểm, tối đa 50 điểm):

1. Bấm công cụ **2D Goal Pose** trên thanh công cụ RViz; bấm tại điểm đích, giữ và
   kéo mũi tên theo hướng muốn đầu xe quay về khi tới điểm đó rồi thả.
2. Nếu muốn đi nhiều điểm, tiếp tục dùng **2D Goal Pose** đặt lần lượt điểm 2, 3…
   Bản đồ hiển thị số `1, 2, 3…`, mũi tên hướng và đường xanh xem trước nối cả chuỗi.
3. Cần sửa thì bấm **Xóa điểm cuối** hoặc **Xóa tuyến**.
4. Khi báo **Đã có đường** và **Có định vị**, bấm **Bắt đầu chạy tuyến** *(không cần giữ L1)*.

Chọn đích chỉ lập đường xem trước, không tự cho xe chạy. Tốc độ đặt hiện tại
là `0,16 m/s`, tiếp cận đích tối thiểu `0,10 m/s`, quay tối đa `0,50 rad/s` (firmware
V3 trần `PWM 180`, `YAW_SCALE = 2,15`). Khi vào trong bán kính `22 cm` quanh mỗi đích,
xe tự chuyển sang **chỉnh đích đa hướng `(vx, vy, wz)`** (tận dụng dịch ngang/lùi
của mecanum kết hợp bảo vệ vật cản 4 phía) để vào đúng tọa độ (`<= 5,5 cm`) và hướng
(`<= 6,9°`) mà không bị vòng lặp quay–trôi. Kênh tín hiệu chạy tuyến dùng **UDP 20 Hz**
để tránh giật/ngắt động cơ khi Wi-Fi nhiễu.

Trong khi chạy, bảng điều khiển hiển thị đang đi tới điểm nào; không sửa tuyến
hoặc đặt lại tư thế khi xe đang được điều khiển.

## Dừng và kết thúc

- **Dừng xe**: dừng tuyến đang chạy hoặc dừng phiên tay cầm.
- Khi lái tay, thả L1 cũng ngắt yêu cầu chuyển động.
- Đóng RViz sẽ kết thúc các phiên điều khiển do bảng này mở. Lần mở sau không tự
  chạy lại đích cũ; phải chọn tuyến và bấm bắt đầu.
- Nếu mất scan/odometry, kết nối hoặc tín hiệu cho phép, chương trình chặn lệnh
  động cơ. Xem thông báo, khôi phục thiết bị và chọn lại tuyến khi cần.

Nếu xe đã rời vị trí đầu đường quá 20 cm sau lúc xem trước, hãy xóa và chọn lại
đích để lập đường từ vị trí hiện tại; đây không phải giới hạn độ dài tuyến.

## Khi cần hỗ trợ

- Không thấy LiDAR/ESP32: kiểm tra nguồn, dây và đúng ổ USB đã đánh dấu.
- Bật nguội xe mà **chưa hiện vị trí xe** hoặc **Tạo bản đồ mới** báo LiDAR không phản hồi (dù đĩa LiDAR vẫn quay): rút dây USB LiDAR ra `1–2 giây` rồi cắm lại đúng ổ cũ, sau đó đóng mở lại **Mecanum Robot** hoặc bấm **Tạo bản đồ mới** *(tránh sụt áp UART lúc Jetson khởi động)*.
- Không thấy tay cầm: ghép lại trên laptop; sau đó bấm **Bật tay cầm**.
- Không có đường: kiểm tra bản đồ đã nạp, vị trí/hướng xe, điểm đích (nên đặt cách tường/vật cản `>= 30 cm`) và vùng vật cản.
- Nút chạy chưa bật: cần có quỹ đạo hợp lệ, định vị còn mới, tay cầm đã tắt và không
  còn phiên quét đang chạy.

Nhật ký tuyến trên laptop ở `~/.local/state/mecanum/nav2/`, gồm các điểm đã chọn,
thông báo từng chặng và lý do dừng. Số đo cuối lượt trên Jetson ở
`~/lidar_test/nav2_trials/`. Log khởi động Nav2/SLAM ở `~/lidar_test/logs/`.

Lệnh dự phòng trên laptop (từ thư mục `~/Mecanum_robot`):

```bash
# 1. Bật / tắt / kiểm tra Wi-Fi hotspot riêng (192.168.50.1)
bash laptop/robot_network.sh on
bash laptop/robot_network.sh status
bash laptop/robot_network.sh off

# 2. Mở RViz kèm bảng điều khiển (tự bật hotspot nếu chưa bật)
bash laptop/robot_rviz.sh

# 3. Kiểm tra kết nối hoặc bảo trì Jetson (không cần nhập mật khẩu)
ping -c 3 192.168.50.2
ssh mecanum-jetson
```
