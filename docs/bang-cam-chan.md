# Bảng cắm chân c21 • NodeMCU ESP-32S V1.1

**Bản tạm 4 mắt** bỏ qua S5. Ngắt nguồn rồi tháo dây tín hiệu P33. Giữ nguyên S3 ở tâm xe và S4 bên phải. Cột thứ năm của chuỗi dữ liệu Serial luôn bằng 0. Firmware dùng S4 và lịch sử đọc S3 để nhận cua phải.

PlatformIO mặc định chọn `nodemcu-32s`. Đọc ký hiệu in cạnh chân trên bo. Ví dụ P25 là GPIO25. Mắt 1 dùng **SVP (GPIO36)**, tránh nhầm với SVN (GPIO39).

| Tín hiệu | NodeMCU ESP-32S mặc định | GPIO NodeMCU | GPIO Goouuu ESP32-S3 nếu chọn `esp32-s3` |
|---|---|---:|---:|
| PWMA • bánh phải | P25 | 25 | 15 |
| AIN1 | P22 | 22 | 16 |
| AIN2 | P27 | 27 | 17 |
| PWMB • bánh trái | P19 | 19 | 11 |
| BIN1 | P21 | 21 | 12 |
| BIN2 | P4 | 4 | 13 |
| STBY | P23 | 23 | 18 |
| DO mắt 1 • ngoài trái | SVP | 36 | 4 |
| DO mắt 2 | P35 | 35 | 5 |
| DO mắt 3 • giữa | P34 | 34 | 6 |
| DO mắt 4 | P32 | 32 | 7 |
| DO mắt 5 • ngoài phải | Bỏ trống P33 | 33 (tắt) | 8 (tắt) |
| Encoder trái nếu có | P16 | 16 | 9 |
| Encoder phải nếu có | P17 | 17 | 10 |
| BOOT | P0 | 0 | 0 |
| LED trạng thái | P2 | 2 | 2 |

Nhìn từ đuôi xe về phía trước để xác định trái và phải. Mắt TCRT5000 dùng DO, vạch đen cho mức HIGH. Đấu AO1/AO2 vào motor phải và BO1/BO2 vào motor trái. Firmware đã đảo chiều kênh trái.

## Nguồn và chạy thử

- Cấp 3V3 cho VCC logic TB6612FNG và các mắt dò tương thích 3,3 V. DO vào ESP32 cần ở mức 3,3 V.
- Nối cực dương hộp 4 pin AA vào VM. Nối chung cực âm hộp pin với GND driver, ESP32 và cảm biến. Cấp nguồn riêng cho bo qua USB khi thử bàn.
- Ngắt VM khi nạp. Kê bánh trước khi nối lại VM vì xe tự khởi hành sau 1,5 giây kể từ lúc bật bo. Kiểm tra hai bánh cùng tiến trước khi đặt xuống sa bàn.

Đối chiếu [cấu hình](../include/config.h), [encoder](../include/wheel_speed.h) và [môi trường build](../platformio.ini).
