# Kết quả mô phỏng HRC 2026

Đạt 60/60 lượt với SPD=185, KP=26.0, KI=1.5, KD=3.0, PIVOT=130.

Thời gian tính bằng giây đến khi ra lệnh dừng, chưa cộng 250 ms phanh. Cột chuẩn dùng động cơ lý tưởng. Các cột còn lại dùng FF và TRIM của firmware với độ trễ giả định. Đây là kết quả mô phỏng.

| Bài | Chuẩn | 1 ms | 10 ms | 20 ms | 30 ms | 40 ms |
|---|---:|---:|---:|---:|---:|---:|
| `hrc2026` | 26.480 | 26.340 | 26.410 | 26.755 | 27.525 | 27.925 |
| `straight` | 0.930 | 1.205 | 1.205 | 1.200 | 1.200 | 1.215 |
| `curve` | 1.100 | 1.100 | 1.100 | 1.100 | 1.120 | 1.135 |
| `hexagon` | 2.670 | 2.865 | 2.840 | 2.950 | 2.995 | 3.065 |
| `right90` | 1.520 | 1.730 | 1.745 | 1.740 | 1.750 | 1.770 |
| `left90` | 1.515 | 1.735 | 1.745 | 1.765 | 1.795 | 1.860 |
| `corner` | 1.265 | 1.420 | 1.435 | 1.460 | 1.420 | 1.420 |
| `cross` | 0.995 | 1.215 | 1.215 | 1.215 | 1.215 | 1.225 |
| `gap` | 1.055 | 1.250 | 1.245 | 1.245 | 1.240 | 1.245 |
| `finish` | 0.810 | 0.960 | 0.960 | 0.965 | 0.970 | 0.980 |

Bài `hrc2026` yêu cầu đi qua 15 mốc theo thứ tự và dừng trong ô trắng với `FINISH_BOX`. Bài `finish` yêu cầu dừng trong ô đen với `FINISH_MARKER`. Bài `gap` có khoảng trắng 100 mm giữa hai đầu nét bo tròn.

Chạy lại bằng `python3 tests/run_course_tests.py`.
