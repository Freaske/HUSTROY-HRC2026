# Kết quả mô phỏng HRC 2026

Đạt 60/60 lượt với SPD=185, KP=26.0, KI=1.5, KD=3.0, PIVOT=130.

Thời gian tính bằng giây đến khi ra lệnh dừng, chưa cộng 250 ms phanh. Cột chuẩn dùng động cơ lý tưởng. Các cột còn lại dùng FF và TRIM của firmware với độ trễ giả định. Đây là kết quả mô phỏng.

| Bài | Chuẩn | 1 ms | 10 ms | 20 ms | 30 ms | 40 ms |
|---|---:|---:|---:|---:|---:|---:|
| `hrc2026` | 28.140 | 27.200 | 27.650 | 27.715 | 28.505 | 28.980 |
| `straight` | 0.930 | 1.205 | 1.205 | 1.200 | 1.200 | 1.215 |
| `curve` | 1.100 | 1.100 | 1.100 | 1.100 | 1.120 | 1.135 |
| `hexagon` | 4.340 | 3.765 | 3.805 | 3.895 | 3.995 | 4.080 |
| `right90` | 1.520 | 1.730 | 1.745 | 1.740 | 1.750 | 1.770 |
| `left90` | 1.515 | 1.735 | 1.745 | 1.765 | 1.795 | 1.860 |
| `corner` | 1.265 | 1.420 | 1.435 | 1.460 | 1.420 | 1.420 |
| `cross` | 0.995 | 1.215 | 1.215 | 1.215 | 1.215 | 1.225 |
| `gap` | 1.055 | 1.250 | 1.245 | 1.245 | 1.240 | 1.245 |
| `finish` | 0.810 | 0.960 | 0.960 | 0.965 | 0.970 | 0.980 |

Bài `hrc2026` yêu cầu đi qua 15 mốc theo thứ tự và dừng trong ô trắng với `FINISH_BOX`. Bài `finish` yêu cầu dừng trong ô đen với `FINISH_MARKER`. Bài `gap` có khoảng trắng 100 mm giữa hai đầu nét bo tròn.

Chạy lại bằng `python3 tests/run_course_tests.py`.

## Chạy toàn tuyến có nhiễu

C21 dùng ba lục giác đều chung cạnh theo bản Goouuu ESP32-S3. Mỗi lượt phải qua ba đỉnh phía dưới trong tổng số 15 mốc theo thứ tự, báo `FINISH_BOX` và có tâm xe trong ô sau phanh. Mô hình c20 dùng lục giác dẹt với mốc khác, nên tỷ lệ hai phiên bản không so sánh trực tiếp được.

| Bộ thử | Seed | Số lượt đạt | Tỷ lệ |
|---|---|---:|---:|
| [Dùng khi tinh chỉnh](noise/c21.csv) | 100000–100999 | 681/1.000 | 68,1% |
| [Kiểm tra độc lập](noise/c21-holdout.csv) | 200000–200999 | 687/1.000 | 68,7% |

Ở bộ độc lập, thời gian trung vị của các lượt đạt là 34,165 giây từ lúc chạy đến lệnh dừng. Có 186 lượt qua mốc 5 ở lục giác thứ ba nhưng chưa tới mốc 6 ở phần bánh răng. Trong 813 lượt báo `FINISH_BOX`, có 126 lượt không đạt đủ điều kiện. Cần kiểm tra thêm lối ra lục giác và nhận diện ô đích trên xe thật.

Mỗi lượt chọn ngẫu nhiên độ lệch hai bánh ±15%, trễ 10–80 ms, hụt tốc 0–30%, lệch vị trí đầu ±15 mm, lệch hướng ±10°, xác suất đảo từng mắt 0–5% mỗi lần đọc và bề rộng vạch 16–22 mm. Các khoảng này là giả định. Tỷ lệ đạt trong mô phỏng không dự báo trực tiếp tỷ lệ trên xe thật.

```sh
python3 sim/noise.py --first 100000 --count 1000 --out c21.csv
python3 sim/noise.py --first 200000 --count 1000 --out c21-holdout.csv
```
