# HRC 2026 · So sánh c19 và c20 dưới nhiễu

> Báo cáo lịch sử dùng sa bàn tại commit `839a4e1`. Xem [kết quả c21](../c21-sim.vi.md) cho sa bàn ba lục giác đều.

**C20 qua 922/1.000 lượt (92,2%)**, tăng 88,4 điểm phần trăm so với c19 trên cùng 1.000 điều kiện. Kết quả chưa đạt mục tiêu 95%. Trên sa bàn chuẩn, c20 chạy trong 26,480 giây, chậm hơn 2,765 giây so với c19. Xem [60 bài kiểm tra chuẩn](../c20-sim.vi.md).

| Chỉ số | [c19](c19.csv) | [c20](c20.csv) |
|---|---:|---:|
| Số lượt qua | 38 | 922 |
| Không khởi hành | 121 | 6 |
| Thời gian trung bình các lượt qua | 36,432 s | 33,529 s |
| Trung vị các lượt qua | 32,048 s | 32,895 s |

Hai nhóm lượt qua khác nhau nên thời gian trung bình không đại diện cho chênh lệch tốc độ trên cùng điều kiện. Thời gian tính từ GO đến lệnh dừng. Mỗi lượt phải qua đủ 15 mốc theo thứ tự, báo FINISH_BOX và có tâm xe nằm trong ô sau khi phanh. Lượt không khởi hành cũng tính là trượt.

## Điều kiện thử

Dùng thông số trong mã nguồn, khoảng cách hai bánh 88 mm, dàn mắt cách trục 48 mm, bước mắt 12 mm, vận tốc danh định 5,6 mm/s cho mỗi đơn vị PWM. Cả hai bản dùng FF và TRIM trong firmware. C20 dùng SPD 185, KP 26, KI 1,5, KD 3 và PIVOT 130.

Từng lượt rút độc lập các tham số theo phân phối đều. Mỗi cặp lượt c19 và c20 có cùng seed và cùng chuỗi nhiễu theo nhịp 5 ms.

| Cột CSV | Giả định |
|---|---|
| mismatch | Chênh lệch hai bánh từ −15% đến +15%. Hệ số trái và phải lần lượt là 1 + mismatch/2 và 1 − mismatch/2 |
| lag_ms | Đáp ứng bậc nhất với hằng số thời gian 10–80 ms |
| loss | Giảm tốc chung 0–30% để mô phỏng pin yếu, giữ cố định trong lượt |
| offset_mm | Dịch ngang vị trí xuất phát ±15 mm |
| heading_deg | Lệch hướng ban đầu ±10° |
| flip_rate | Xác suất đảo bit 0–5% độc lập cho từng mắt và từng nhịp, kể cả 3 nhịp trước GO |
| width_mm | Bề rộng line 16–22 mm, giữ cố định trong lượt |

C20 lọc theo đa số khi xuất phát từ ô trắng, dùng 7 mẫu trong 300 ms đầu rồi 5 mẫu. Xe quét tìm line nếu chưa thấy lối ra sau 300 ms. Trên cung đứt nét, xe giới hạn góc lái để tránh rẽ vào nhánh STOP. Sau cung này, PWM nền giới hạn ở 130 để giảm văng tại các góc liên tiếp. Xe dùng chuỗi ba vạch ngang để nhận biết đoạn về đích.

## Các lượt c20 trượt

| Nguyên nhân quan sát | Lượt |
|---|---:|
| Quá thời gian tìm line | 28 |
| Báo FINISH_BOX nhưng thiếu mốc hoặc dừng ngoài ô | 26 |
| Tín hiệu mơ hồ kéo dài | 10 |
| Không khởi hành | 6 |
| Hết thời gian chạy | 6 |
| Không tìm thấy line xuất phát | 1 |
| Nhận nhầm vạch đích | 1 |

Ở nhóm nhiễu 4–5%, c20 qua 180/210 lượt (85,7%). Mô hình chưa đo độ trượt lốp, rung cơ khí, thay đổi ánh sáng đồng thời ở nhiều mắt hay đặc tính điện của pin. Kết quả không dự báo trực tiếp tỷ lệ qua của xe thật.

## Chạy lại

Dùng Python 3 và trình biên dịch C++17 tại thư mục gốc. Nhóm chỉnh tham số dùng seed 0–499. Nhóm đánh giá riêng dùng 100000–100999. Chạy cùng trình mô phỏng c20 cho cả hai bản.

```sh
python3 sim/noise.py --out /tmp/c20-results.csv
base=$(mktemp -d)
git archive 3f8e137 include src tests/host | tar -x -C "$base"
python3 sim/noise.py --source "$base" --out /tmp/c19-results.csv
python3 sim/noise.py --first 100123 --count 1 --out /tmp/replay.csv
python3 tests/run_course_tests.py
```
