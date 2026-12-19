# Kết quả mô phỏng HRC 2026

Đạt 60/60 lượt với SPD=185, KP=28.0, KI=1.5, KD=2.6, PIVOT=130.

Thời gian tính bằng giây đến khi ra lệnh dừng, chưa cộng 250 ms phanh. Cột chuẩn dùng động cơ lý tưởng. Các cột còn lại dùng FF và TRIM của firmware với độ trễ giả định. Đây là kết quả mô phỏng.

| Bài | Chuẩn | 1 ms | 10 ms | 20 ms | 30 ms | 40 ms |
|---|---:|---:|---:|---:|---:|---:|
| `hrc2026` | 23.715 | 24.445 | 24.435 | 24.795 | 25.045 | 25.345 |
| `straight` | 0.930 | 1.205 | 1.195 | 1.195 | 1.200 | 1.205 |
| `curve` | 1.040 | 1.070 | 1.090 | 1.100 | 1.095 | 1.135 |
| `hexagon` | 2.660 | 2.790 | 2.830 | 2.950 | 2.970 | 3.040 |
| `right90` | 1.505 | 1.725 | 1.715 | 1.735 | 1.735 | 1.755 |
| `left90` | 1.510 | 1.730 | 1.735 | 1.760 | 1.800 | 1.850 |
| `corner` | 1.260 | 1.410 | 1.430 | 1.375 | 1.395 | 1.410 |
| `cross` | 0.995 | 1.215 | 1.210 | 1.210 | 1.210 | 1.215 |
| `gap` | 1.055 | 1.250 | 1.245 | 1.230 | 1.240 | 1.245 |
| `finish` | 0.810 | 0.960 | 0.960 | 0.965 | 0.970 | 0.975 |

Bài `hrc2026` yêu cầu đi qua 15 mốc theo thứ tự và dừng trong ô trắng với `FINISH_BOX`. Bài `finish` yêu cầu dừng trong ô đen với `FINISH_MARKER`. Bài `gap` có khoảng trắng 100 mm giữa hai đầu nét bo tròn.

Chạy lại bằng `python3 tests/run_course_tests.py`.
