# Mạng riêng của robot

Laptop dùng hai adapter: Wi-Fi tích hợp phát mạng robot, USB Wi-Fi thu Internet.
Máy này dùng `wlp3s0` phát và `wlxe443cfef566b` thu. Jetson dùng USB Wi-Fi MAC
`58:04:4f:21:72:ac`; profile gắn với MAC để không phụ thuộc số thứ tự USB.

| Thành phần | Thiết lập |
|---|---|
| SSID robot | Mecanum-Robot |
| Bảo mật | WPA2, 2,4 GHz |
| Laptop | 192.168.50.1/24 |
| Jetson sau khi cài profile | 192.168.50.2/24 |
| DHCP cho thiết bị khác | 192.168.50.10–192.168.50.254 |

Mật khẩu ngẫu nhiên được lưu riêng, quyền 600, tại
`~/.config/mecanum/network.json`. Không đưa file này vào GitHub. Khi cài cho
máy Linux khác, dùng cùng thông tin mạng của xe hoặc cấu hình lại cả hai đầu.

## Cài lần đầu

1. Laptop cần NetworkManager, Python 3 với `python3-dbus`, curl; hai adapter Wi-Fi.
2. Kết nối Internet trên USB Wi-Fi trước. Profile cần tên `Mecanum-Uplink` và lưu
   mật khẩu qua NetworkManager để tự kết nối. Kiểm tra Internet qua đúng adapter.
3. Chạy script cấu hình hotspot với tên adapter thực tế và MAC Wi-Fi Jetson:

   ```bash
   /usr/bin/python3 laptop/configure_hotspot.py \
     --ap-interface wlp3s0 --uplink-interface wlxe443cfef566b \
     --jetson-mac 58:04:4f:21:72:ac --start
   ```

4. Chép `jetson/install_robot_network.py` và file JSON riêng sang Jetson. Giữ
   quyền 600 cho file JSON. Trên Jetson, chạy một lần:

   ```bash
   sudo python3 /home/trong/install_robot_network.py /home/trong/.config/mecanum/network.json
   ```

   Script cài profile hệ thống, tự kết nối, IP cố định, tắt tiết kiệm điện Wi-Fi.
   Tác vụ chuyển mạng chạy độc lập với SSH sau 3 giây. Phiên SSH cũ có thể ngắt.
   Nếu không kết nối/ping được laptop, Jetson quay về mạng cũ sau khoảng 2 phút.
   Giữ profile mạng cũ; không thay IP cố định cho mạng gia đình.

5. Kiểm tra SSH tại IP mới, Internet hai máy và kết nối lại sau khởi động.
   Bước kiểm tra này chưa được coi là hoàn tất chỉ vì script đã được chép lên xe.

## Lệnh dùng hằng ngày trên laptop

Từ thư mục repo:

```bash
bash laptop/robot_network.sh on
bash laptop/robot_network.sh status
```

Tắt hotspot, vẫn giữ Internet USB Wi-Fi:

```bash
bash laptop/robot_network.sh off
```

Các profile hotspot/uplink được bật tự kết nối. Cần kiểm tra khởi động nguội
trước khi bàn giao; không hứa kết nối tự động khi chưa nghiệm thu.

## Trạng thái triển khai

- Hotspot `Mecanum-Hotspot` (`192.168.50.1/24`, WPA2 2,4 GHz) và client Jetson `Mecanum-Robot` (`192.168.50.2/24`, gắn cố định MAC `58:04:4f:21:72:ac`) đã hoạt động ổn định.
- Đã xóa vĩnh viễn các profile Wi-Fi cũ (`T4`, `Rua`) khỏi Jetson; Jetson hiện chỉ còn duy nhất mạng Wi-Fi **`Mecanum-Robot`** (`autoconnect=yes`), tránh tuyệt đối tình trạng tự bám nhầm mạng khác khi bật xe.
- Lưu ý: mặc định trên laptop sau khi khởi động lại, hotspot không tự bật; bật bằng biểu tượng **Wi-Fi Mecanum** hoặc `bash laptop/robot_network.sh on` (biểu tượng **Mecanum Robot** cũng tự gọi lệnh bật hotspot trước khi mở RViz).

Laptop này đã có alias SSH `mecanum-jetson` (đã cài khóa không cần mật khẩu):

```bash
ssh mecanum-jetson
```

Máy Linux khác cần chạy `laptop/install_laptop.sh --install-deps --pair` để tạo khóa SSH riêng và nạp cấu hình `~/.config/mecanum/jetson.env`, cùng với file mạng riêng `network.json` do người bàn giao cung cấp riêng.
