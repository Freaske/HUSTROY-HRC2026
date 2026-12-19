# HUSTROY-HRC2026

**Bản tạm c21-4eye dùng S1–S4.** Ngắt nguồn trước khi tháo S5 (P33). Giữ nguyên vị trí bốn mắt, S3 vẫn ở giữa. Khi thay S5, đặt `SENSOR5_DISABLED_4EYE_HOTFIX` thành `false` trong [config.h](include/config.h) rồi build và nạp lại.

Firmware dùng TB6612FNG và TCRT5000 đọc DO. PlatformIO mặc định build cho **NodeMCU ESP-32S V1.1** (`nodemcu-32s`). Xem [bảng cắm chân theo nhãn trên bo](docs/bang-cam-chan.md). Nếu dùng Goouuu ESP32-S3, chọn riêng `esp32-s3`.

Xe tự khởi hành sau 1,5 giây. Ngắt nguồn motor VM trước khi nạp. Thông số mặc định là SPD 185, KP 26, KI 1,5, KD 3 và PIVOT 130.

Xem [kết quả mô phỏng c21 khi còn đủ 5 mắt](docs/c21-sim.vi.md) với ba lục giác đều nối nhau.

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
pio run
python3 tests/run_host_tests.py
```

Để nạp NodeMCU ESP-32S, ngắt nguồn motor VM, đóng Serial Monitor rồi chạy `pio run -t upload`. Xem [hướng dẫn nạp qua USB](docs/esp32-upload-guide.vi.md).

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
