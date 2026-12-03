# Kiểm thử firmware ESP32 trên máy tính

Biên dịch firmware cùng các hàm Arduino giả lập (thư mục `stub/`) để chạy 20
trường hợp: đổi chân, watchdog, ramp đồng bộ, GAIN, timeout, gói sai, lỗi tràn
`millis()` và tương thích bắt tay với `mecanum_bridge.py`.

    cd esp32/test_host
    g++ -std=c++17 -Wall -Istub -x c++ fw_test.cpp -o fw_test && ./fw_test

Kết quả mong đợi: `Tong: 20 dat, 0 khong dat`. Đây chỉ là kiểm thử logic,
vẫn cần biên dịch bằng Arduino-ESP32 core 3.x và thử trên xe kê bánh.
