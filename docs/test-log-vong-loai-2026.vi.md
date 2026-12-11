# Log chạy giả lập Vòng loại HRC 2026

- Tham số: `KP=28.0`, `KD=2.6`, `SPD=170`, `PIVOT=130`, `BUMP=105`

| Bài test | Thời gian (s) | Quãng đường (mm) | Kết quả | Max |e| | Mất line (tick) | Pivot (tick) | Gear (tick) | Gờ giảm tốc (tick / PWM) |
|---|---:|---:|---|---:|---:|---:|---:|---|
| `qual2026` | 2.32 | 1054.4 | LINE_AMBIGUOUS | 2.00 | 39 | 181 | 162 | 0 |
| `hust_full` | 9.02 | 5558.9 | Qua mốc | 2.00 | 99 | 154 | 427 | 230 (48..115) |
| `hrc2026` | 11.18 | 7708.4 | Qua mốc | 1.50 | 134 | 46 | 340 | 0 |
| `hust90` | 4.03 | 1712.8 | Qua mốc | 2.00 | 4 | 130 | 495 | 0 |
| `gear` | 2.67 | 1022.2 | Qua mốc | 2.00 | 0 | 54 | 369 | 0 |
| `bumps` | 1.54 | 1002.1 | Qua mốc | 0.00 | 0 | 0 | 0 | 219 (105..110) |
| `hexagon` | 0.30 | 139.1 | LINE_AMBIGUOUS | 0.00 | 0 | 0 | 0 | 0 |
| `invert` | 0.47 | 283.7 | LINE_AMBIGUOUS | 0.00 | 2 | 0 | 0 | 25 (0..105) |
| `straight` | 1.10 | 1003.9 | Qua mốc | 0.00 | 0 | 0 | 0 | 0 |
| `curve` | 1.05 | 722.9 | Qua mốc | 1.50 | 0 | 0 | 0 | 0 |
| `corner` | 1.34 | 928.9 | Qua mốc | 2.00 | 25 | 25 | 0 | 0 |
| `cross` | 2.99 | 1026.1 | LINE_LOST_TIMEOUT | 0.00 | 301 | 0 | 0 | 245 (0..110) |
| `gap` | 2.06 | 493.0 | LINE_LOST_TIMEOUT | 0.00 | 301 | 0 | 0 | 0 |
| `finish` | 0.85 | 646.5 | LINE_AMBIGUOUS | 0.00 | 0 | 0 | 0 | 25 (0..110) |

## Chi tiết lỗi / trạng thái dừng

- **`qual2026`**: dừng với `LINE_AMBIGUOUS` tại `t=2320 ms`, vị trí `(1223.0, 2227.7) mm`, `BITS=11111`, `LINE=INTERSECTION`, `PWM=(0, 0)`.
- **`hexagon`**: dừng với `LINE_AMBIGUOUS` tại `t=300 ms`, vị trí `(294.1, 360.0) mm`, `BITS=11111`, `LINE=INTERSECTION`, `PWM=(0, 0)`.
- **`invert`**: dừng với `LINE_AMBIGUOUS` tại `t=470 ms`, vị trí `(438.7, 310.0) mm`, `BITS=11011`, `LINE=INTERSECTION`, `PWM=(0, 0)`.
- **`cross`**: dừng với `LINE_LOST_TIMEOUT` tại `t=2990 ms`, vị trí `(1181.1, 310.0) mm`, `BITS=00000`, `LINE=LINE_LOST`, `PWM=(0, 0)`.
- **`gap`**: dừng với `LINE_LOST_TIMEOUT` tại `t=2060 ms`, vị trí `(648.0, 310.0) mm`, `BITS=00000`, `LINE=LINE_LOST`, `PWM=(0, 0)`.
- **`finish`**: dừng với `LINE_AMBIGUOUS` tại `t=850 ms`, vị trí `(801.5, 310.0) mm`, `BITS=11111`, `LINE=INTERSECTION`, `PWM=(0, 0)`.
