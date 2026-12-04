# HUSTROY-HRC2026

Firmware ESP32 + PlatformIO (`line-follow-v5-hrc2026-c9`) với TB6612FNG, năm mắt TCRT5000 đọc DO và bộ điều khiển LINE_FOLLOW V5 cho sa bàn HUSTROY HRC 2026.
- Bật nguồn chờ 2 giây rồi tự tiến thẳng tối đa 1 giây để thoát ô `START` trắng qua viền 0,35 cm và bắt vạch đen (`BASE_SPEED = 150`, `MAX_SPEED = 250`, `KP = 48`, `KD = 3.2`; nhấn nút `BOOT` để dừng hoặc chạy lại).
- Nhận diện và đỗ giữa ô `FINISH` sau 3 chặng (`R500` → thẳng cạnh trên → góc 90° cuối) kèm lọc viền 0,35 cm.
- Driver dùng GPIO 25/22/27/19/21/4/23; thứ tự ngõ DO trái sang phải là 36/35/34/32/33 (vạch đen HIGH).

Đọc [profile, bằng chứng và quy trình kiểm thử LINE_FOLLOW V5](docs/line-follow-v5.vi.md).

Đọc [quy trình cho bản motor đang bật](docs/manual-motor-bench.vi.md).

Tài liệu cho đợt test của Nam gồm [chỉnh tham số và log trên điện thoại](docs/test-link.vi.md),
[kịch bản test sa bàn](docs/ke-hoach-test.vi.md) và [khảo sát encoder](docs/encoder.vi.md).

## Bàn thử xe trên laptop

Cắm USB của xe, đóng Serial Monitor, rồi chạy `python dashboard/server.py` (cần
`pyserial`, có sẵn trong Python của PlatformIO). Trình duyệt tự mở trang
`http://127.0.0.1:8770`: chọn cổng, bấm **Kết nối**.

- **Motor:** giữ nút để chạy tiến/lùi/xoay hoặc theo 2 thanh trượt; thả tay là dừng,
  firmware tự dừng sau 1 s nếu mất kết nối. Đo vùng chết motor và lưu `FF=` vào xe.
- **Cảm biến:** 5 mắt hiển thị trực tiếp trên dải sa bàn; hiệu chuẩn 6 bước giống
  `scripts/line_trial.py calibrate`.
- **Lượt chạy:** bật tự chạy, xem biểu đồ vị trí vạch và lệnh 2 bánh; mỗi lượt tự lưu
  thống kê vào `dashboard/runs/runs.csv` và log 50 mẫu/giây vào `dashboard/runs/run-*.txt`.

Nút **Dừng xe** (hoặc phím Space) gửi `!`: dừng và khóa xe ngay. Tắt trang/server trước
khi nạp firmware, vì server giữ cổng COM.

## Mô phỏng xe trên sa bàn

Chạy `python3 sim/run.py` (cần Python 3 và trình biên dịch `c++` hỗ trợ C++17),
rồi mở [sa bàn mô phỏng](http://127.0.0.1:8765). Chọn bài, chỉnh `KP`, `KD`,
PWM nền và bấm **Chạy mô phỏng**. Có thể tạm dừng, tua hoặc xem từng nhịp
điều khiển. Chạy `python3 sim/run.py --demo` để xem kết quả sáu bài trong terminal.

Sa bàn tập có đoạn thẳng 1 m, cua R100, góc nhọn, ngã tư, đoạn đứt line và ô
đích mô phỏng. Chương trình biên dịch firmware C++ với GPIO ảo và cấp tín hiệu
từ năm mắt dò. Khi xe qua mốc kiểm tra, trình mô phỏng gửi `STOP`. Firmware tự
quyết định dừng khi mất line, gặp mẫu giao nhau hoặc hết thời gian chạy.
Kích thước xe, vị trí mắt dò và hệ số PWM sang tốc độ là giả định của mô hình 2D.

## Firmware ESP32

```sh
pio run -e esp32dev
python3 tests/run_host_tests.py
```

Lần đầu nạp board thật: đọc [hướng dẫn USB-C, Upload và Serial Monitor](docs/esp32-upload-guide.vi.md).
Hướng dẫn upload cũng mô tả bản chẩn đoán cũ: muốn trở lại bản đó, đặt
MOTOR_HARDWARE_ENABLED=false trước khi build/nạp.

Serial 115200 baud, viết HOA và Enter:

- `MODE MOTOR_TEST`, rồi `ARM`: `LEFT 30`, `RIGHT -30`, `BOTH 30`, `SET 50 30`; timeout 10 s và tự DISARM.
- `MODE SENSOR_TEST`: motor dừng. Với DO, `DIG` cho biết mức điện 0/1 và `BIN` cho biết mắt nào thấy vạch.
  Với AO, `RAW` là ADC thô, `THR` là ngưỡng giữa trắng/đen và `POL` là cực tính.
- `MODE LINE_FOLLOW`: dùng `SPD=60` cho lượt đầu, đặt vạch gần giữa, `ARM`, đợi tín hiệu ổn định rồi `GO`.
  Khi dùng AO, xem profile qua `CAL?`. Profile đã lưu có ưu tiên.
- `STOP` dừng và giữ ARM; `DISARM` dừng và khóa lại. `!` dừng + DISARM không cần Enter, sau đó Enter để xóa dòng.
- `HELP`, `STATUS` xem hướng dẫn/trạng thái. Nút mode nếu được bật chỉ chọn chế độ.

Để hiệu chuẩn AO, đo năm giá trị `RAW` từ S1 đến S5 trên nền trắng và trên vùng đen
cùng vật liệu với vạch, giữ nguyên độ cao gá. Khi xe đang dừng, gửi `CAL=WHITE/BLACK`
với năm số phân cách bằng dấu phẩy cho mỗi mẫu. Mỗi mắt cần chênh ít nhất 80 điểm
ADC. Mặc định biên lọc nhiễu trắng bằng 1/8 độ chênh về phía đen. Có thể thay bằng
`/FLOOR` với năm giá trị biên nền trắng đã đo. Dịch vạch qua từng mắt trong
`SENSOR_TEST` để kiểm tra `BIN`, rồi dùng `SAVE` để lưu profile trên ESP32.

`LIMIT=` đặt thời lượng mỗi lượt LINE_FOLLOW. Khi mất vạch, xe tìm theo hướng lệch
đã ghi nhận. Với DO, nếu vừa thấy vạch ở mắt ngoài cùng hoặc cặp mắt liền nhau sát mép, xe ưu tiên
phía đó tới 230 ms trước khi đổi hướng tìm. Nếu chưa biết hướng thì thả trôi. Sau 300 ms mất vạch hoặc 80 ms
gặp mẫu giao nhau, xe dừng và DISARM. `TRACE=1` bật log chi tiết 50 Hz.
Đổi chế độ luôn DISARM.

Đọc [hướng dẫn thử từng bánh, ARM/DISARM và ghi nhận chiều motor](docs/physical-motor-first-drive.vi.md).

Đọc [hướng dẫn tích hợp và năm bài học tiếng Việt](docs/sensor-pid-integration.vi.md)
trước khi cấu hình phần cứng.

[Hướng dẫn motor của pha trước](docs/tb6612-guide.vi.md) vẫn là tài liệu bổ trợ;
hướng dẫn tích hợp ở trên mô tả giao diện chế độ hiện tại.
