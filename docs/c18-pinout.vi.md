# HUSTROY HRC 2026 · ESP32 và TB6612FNG · c18

Đối chiếu với [config.h](../include/config.h). Số trong bảng là GPIO của ESP32. Cấu hình mô phỏng có chân giả lập riêng.

**Ngắt nguồn động cơ VM trước khi nạp.** Xe có thể tự chạy sau 1,5 giây khi cấp nguồn hoặc reset. Kê bánh khỏi mặt đất khi kiểm tra chiều quay.

## Cảm biến TCRT5000

Nhìn từ sau xe về phía trước. Dùng ngõ DO, cấp 3V3 và nối chung GND. Firmware đọc HIGH trên line đen, LOW trên nền trắng.

| Mắt | Vị trí | GPIO |
|---|---|---|
| S1 | Ngoài trái | 36 (VP) |
| S2 | Trong trái | 35 |
| S3 | Giữa | 34 |
| S4 | Trong phải | 32 |
| S5 | Ngoài phải | 33 |

Đưa vạch đen hẹp qua từng mắt từ trái sang phải. Dãy mong đợi là `10000 → 01000 → 00100 → 00010 → 00001`.

## Driver TB6612FNG

| Chân | Nối tới |
|---|---|
| PWMA | GPIO25 |
| AIN1 | GPIO22 |
| AIN2 | GPIO27 |
| AO1, AO2 | Động cơ phải, đã đảo chiều trong code |
| PWMB | GPIO19 |
| BIN1 | GPIO21 |
| BIN2 | GPIO4 |
| BO1, BO2 | Động cơ trái |
| STBY | GPIO23 |
| VCC | 3V3 |
| VM | Cực dương nguồn động cơ phù hợp với motor và driver |
| GND | Chung GND ESP32, cảm biến và cực âm nguồn động cơ |

BOOT dùng GPIO0, LED trạng thái dùng GPIO2. Không cần đổi dây từ cấu hình c17.

## Chạy thử

- Khi xe dừng, dùng Serial 115200, gửi từng lệnh trên một dòng. Dùng `GET` để kiểm tra thông số. Đổi mặc định tốc độ trong bản này khiến firmware bỏ qua bộ thông số đã lưu với mặc định cũ. Dữ liệu hiệu chuẩn cảm biến được giữ riêng.
- Mặc định `SPD=185`, tăng dần đến PWM nền 220 khi bám giữa ổn định. Khi thấy nhánh liền sau đoạn tăng tốc, xe hãm 15 ms rồi dò ở PWM nền tối đa 90. `PIVOT=130` giới hạn lúc xoay tìm lại line sau góc gắt.
- Nếu xe trôi thẳng qua đỉnh cua, thử `SPD=170` trước. Nếu xe xoay quá hướng khi tìm line, thử `PIVOT=115`. Mỗi lần chỉ đổi một giá trị. Dùng `SAVE` sau khi đã thử trên sa bàn.
- Chạy `python3 sim/run.py --demo` để kiểm tra lại. Báo cáo demo cộng cả 250 ms hãm sau lệnh dừng. Thêm `--motor-lag-ms 20` để thử mô hình đáp ứng bậc nhất 20 ms với FF và TRIM của firmware. Mô hình chuẩn bỏ qua độ trễ động cơ, bù vùng chết và độ lệch hai bánh.
