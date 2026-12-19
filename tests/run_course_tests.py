"""Run all HRC simulations and print a Markdown report. Exit nonzero on failure."""
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
import run as sim


def main():
    rows = {track: [] for track in sim.TRACKS}
    failed = []
    for lags in ((0,), (1, 10, 20, 30, 40)):
        with tempfile.TemporaryDirectory(prefix="hrc-course-") as tmp:
            exe = sim.build(Path(tmp), firmware_motors=bool(lags[0]))
            cfg = json.loads(sim.invoke(exe))
            parameters = [cfg[k] for k in ("kp", "ki", "kd", "speed", "pivot", "bump")]
            for lag in lags:
                for track in sim.TRACKS:
                    data = json.loads(sim.invoke(exe, track, *parameters, lag))
                    stop = next(f for f in data["frames"] if not f["running"])
                    expected = {"hrc2026": "FINISH_BOX", "finish": "FINISH_MARKER"}.get(track, "STOP")
                    count = len(data["track"]["checkpoints"])
                    passed = (data["checkpointReached"] and data["checkpointsPassed"] == count
                              and count > 0 and stop["stop"] == expected)
                    rows[track].append(f"{stop['t'] / 1000:.3f}" if passed else "Lỗi")
                    if not passed:
                        failed.append(f"- {track}, {lag} ms, {data['checkpointsPassed']}/{count} mốc, {stop['stop']}")
                    if track == "hrc2026":
                        course_count = count

    print("# Kết quả mô phỏng HRC 2026\n")
    print(f"Đạt {sum(map(len, rows.values())) - len(failed)}/{sum(map(len, rows.values()))} lượt "
          f"với SPD={cfg['speed']}, KP={cfg['kp']}, KI={cfg['ki']}, KD={cfg['kd']}, PIVOT={cfg['pivot']}.\n")
    print("Thời gian tính bằng giây đến khi ra lệnh dừng, chưa cộng 250 ms phanh. "
          "Cột chuẩn dùng động cơ lý tưởng. Các cột còn lại dùng FF và TRIM của firmware "
          "với độ trễ giả định. Đây là kết quả mô phỏng.\n")
    print("| Bài | Chuẩn | 1 ms | 10 ms | 20 ms | 30 ms | 40 ms |")
    print("|---|---:|---:|---:|---:|---:|---:|")
    for track, times in rows.items():
        print(f"| `{track}` | " + " | ".join(times) + " |")
    print(f"\nBài `hrc2026` yêu cầu đi qua {course_count} mốc theo thứ tự và dừng trong ô trắng "
          "với `FINISH_BOX`. Bài `finish` yêu cầu dừng trong ô đen với `FINISH_MARKER`. "
          "Bài `gap` có khoảng trắng 100 mm giữa hai đầu nét bo tròn.\n")
    print("Chạy lại bằng `python3 tests/run_course_tests.py`.")
    if failed:
        print("\n" + "\n".join(failed))
        sys.exit(1)


if __name__ == "__main__":
    main()
