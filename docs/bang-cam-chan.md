# Bảng Cắm Chân Robot Dò Line HUSTROY — Goouuu-ESP32-S3 (4x AA, HRC 2026)

Tài liệu đối chiếu đúng theo cấu hình firmware mới trong `include/config.h` (`board = esp32-s3-devkitc-1`, `default_envs = esp32-s3`) và `include/wheel_speed.h`.

> [!IMPORTANT]
> Phiên bản này đã chuyển sang **Goouuu-ESP32-S3** (không dùng DOIT ESP32 cũ nữa) và tối ưu lại logic dừng ô **Finish** cho nguồn **4 viên pin AA (~4.8–6V)**.

---

## 1. Driver Động Cơ TB6612FNG ↔ Goouuu-ESP32-S3

| Chân TB6612FNG | Chân Goouuu-ESP32-S3 | Vai trò | Ghi chú cấu hình |
|---|---|---|---|
| **PWMA** | **GPIO 15** | PWM bánh **PHẢI** | Kênh A (`MOTOR_PWMA_PIN = 15`) |
| **AIN1** | **GPIO 16** | Chiều bánh **PHẢI** | `INVERT_RIGHT_MOTOR = true` |
| **AIN2** | **GPIO 17** | Chiều bánh **PHẢI** | — |
| **PWMB** | **GPIO 11** | PWM bánh **TRÁI** | Kênh B (`LEFT_MOTOR_IS_CHANNEL_A = false`) |
| **BIN1** | **GPIO 12** | Chiều bánh **TRÁI** | `INVERT_LEFT_MOTOR = false` |
| **BIN2** | **GPIO 13** | Chiều bánh **TRÁI** | — |
| **STBY** | **GPIO 18** | Bật/tắt cầu H | `HIGH` = chạy / phanh điện Short Brake; `LOW` = ngắt |
| **AO1 / AO2** | Motor **PHẢI** | 2 dây động cơ phải | Nếu quay ngược thì đảo 2 dây (hoặc đổi `INVERT_RIGHT_MOTOR`) |
| **BO1 / BO2** | Motor **TRÁI** | 2 dây động cơ trái | Nếu quay ngược thì đảo 2 dây (hoặc đổi `INVERT_LEFT_MOTOR`) |
| **VM** | Dương (`+`) hộp **4x AA** | Nguồn động cơ | **Ngắt `VM` khi cắm USB nạp code** |
| **VCC** | **3V3** trên S3 | Nguồn logic TB6612 | Dùng mức logic 3.3V |
| **GND** | **GND** trên S3 & Âm (`-`) pin | Mass chung | **Bắt buộc nối chung GND** giữa 4x AA, TB6612 và S3 |

---

## 2. Dãy 5 Cảm Biến Hồng Ngoại TCRT5000 (`DIGITAL_DO`) ↔ Goouuu-ESP32-S3

Thứ tự nhìn từ trên xuống theo chiều xe tiến về phía trước (**Trái ngoài cùng → Phải ngoài cùng**). Cả 5 chân đều nằm trên **ADC1** nên dùng được cả `DIGITAL_DO` lẫn `ANALOG_AO` kể cả khi bật Wi-Fi:

| Mắt cảm biến | Chân `DO` → Goouuu-ESP32-S3 | Vị trí trên thanh cảm biến |
|---|---|---|
| **S1** | **GPIO 4** | Ngoài cùng bên **TRÁI** |
| **S2** | **GPIO 5** | Giữa-trái |
| **S3** | **GPIO 6** | **CHÍNH GIỮA** |
| **S4** | **GPIO 7** | Giữa-phải |
| **S5** | **GPIO 8** | Ngoài cùng bên **PHẢI** |
| **VCC** | **3V3** trên S3 | Cấp 3.3V để tín hiệu `DO` an toàn cho chân ESP32-S3 |
| **GND** | **GND** chung | Nối chung GND |

- Logic đọc mặc định (`INVERT_LINE_SENSOR = false`): `DO = LOW` trên nền trắng, `DO = HIGH` trên vạch đen.

---

## 3. Chân Tích Hợp & Tùy Chọn

| Chức năng | Chân Goouuu-ESP32-S3 | Ghi chú |
|---|---|---|
| **LED trạng thái** | **GPIO 2** | Có thể nối LED ngoài + trở `220–330Ω` xuống GND (nháy kép mỗi `1000 ms`, sáng liền khi đang chạy) |
| **Nút khởi động / dừng** | **GPIO 0** (`BOOT`) | Nút `BOOT` có sẵn trên board (nhấn-nhả để đếm ngược `1.5 s` rồi chạy, hoặc bấm dừng) |
| **Encoder bánh trái** *(tùy chọn)* | **GPIO 9** | Chỉ dùng đo tốc độ telemetry (`include/wheel_speed.h`) |
| **Encoder bánh phải** *(tùy chọn)* | **GPIO 10** | Chỉ dùng đo tốc độ telemetry (`include/wheel_speed.h`) |

---

## 4. Các Chân TUYỆT ĐỐI TRÁNH Trên Goouuu-ESP32-S3 (N16R8)

- **GPIO 33, 34, 35, 36, 37** (và Flash **26–32**): Dùng nội bộ cho Octal PSRAM/Flash — cắm vào sẽ treo/reset board.
- **GPIO 19, 20**: USB Native (`D-`, `D+`).
- **GPIO 43, 44**: UART0 (`TX`, `RX`) dùng nạp code & Serial Monitor (`115200` baud).
- **GPIO 0, 3, 45, 46**: Chân strapping lúc khởi động.
- **GPIO 38 / 48**: LED RGB onboard trên board S3 (không dùng cho motor/cảm biến).

---

## 5. Lưu Ý Nạp Code & Nguồn 4 Viên Pin AA

1. **Cổng USB-C để nạp code:** Trên Goouuu-ESP32-S3 có 2 cổng USB-C — cắm vào cổng **`UART` / `COM`** (cổng có chip USB-UART), không cắm nhầm cổng `USB` OTG.
2. **Nguồn 4x AA (~4.8–6V):**
   - Áp thấp hơn pin 2S 18650 nên khi đề-pa hoặc phanh gắt rất dễ sụt áp gây reset (`BROWNOUT`).
   - Khuyến nghị: gắn thêm **tụ hóa `470µF–1000µF` (>= 10V)** song song cực `+` và `-` ngay chỗ cấp nguồn `VM` (và dùng 4 viên AA còn khỏe).
3. **Ngắt nguồn `VM` / kê bánh xe lên** trước khi nạp code hoặc bật nguồn (vì firmware bật `POWER_ON_LAUNCH_ENABLED = true`: sau `1.5 s` bật nguồn xe tự chạy thẳng ở PWM `125` trong tối đa `1 s`).
4. **Lệnh biên dịch / nạp mặc định:**
   ```bash
   pio run -e esp32-s3 -t upload
   # hoặc bản có Wi-Fi dashboard:
   pio run -e esp32-s3-wifi -t upload
   ```
