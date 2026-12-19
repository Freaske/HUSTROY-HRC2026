# Bảng cắm chân HUSTROY HRC 2026 • c21

Chọn đúng cột theo bo mạch. Các số trong bảng là **GPIO**, không phải số thứ tự chân trên hàng cắm. PlatformIO mặc định chọn Goouuu ESP32-S3.

| Thiết bị | Goouuu ESP32-S3 | ESP32 thường |
|---|---|---|
| Môi trường PlatformIO | `esp32-s3` hoặc `esp32-s3-wifi` | `esp32dev` |
| TB6612FNG PWMA / AIN1 / AIN2 • phải | 15 / 16 / 17 | 25 / 22 / 27 |
| TB6612FNG PWMB / BIN1 / BIN2 • trái | 11 / 12 / 13 | 19 / 21 / 4 |
| STBY | 18 | 23 |
| DO mắt 1 • ngoài trái | 4 | 36 (VP) |
| DO mắt 2 | 5 | 35 |
| DO mắt 3 • giữa | 6 | 34 |
| DO mắt 4 | 7 | 32 |
| DO mắt 5 • ngoài phải | 8 | 33 |
| Encoder trái / phải nếu có | 9 / 10 | 16 / 17 |
| BOOT / LED trạng thái | 0 / 2 | 0 / 2 |

Nhìn từ đuôi xe về phía trước để xác định trái và phải. Mắt TCRT5000 dùng DO, vạch đen cho mức HIGH. Đấu AO1/AO2 vào motor phải và BO1/BO2 vào motor trái. Firmware đã đảo chiều kênh phải.

## Nguồn và chạy thử

- Cấp 3V3 cho VCC logic TB6612FNG và các mắt dò tương thích 3,3 V. DO vào ESP32 cần ở mức 3,3 V.
- Nối cực dương hộp 4 pin AA vào VM. Nối chung cực âm hộp pin với GND driver, ESP32 và cảm biến. Cấp nguồn riêng cho bo qua USB khi thử bàn.
- Ngắt VM khi nạp. Kê bánh trước khi nối lại VM vì xe tự khởi hành sau 1,5 giây kể từ lúc bật bo. Kiểm tra hai bánh cùng tiến trước khi đặt xuống sa bàn.

Đối chiếu [cấu hình](../include/config.h), [encoder](../include/wheel_speed.h) và [môi trường build](../platformio.ini).
