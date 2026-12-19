#!/usr/bin/env python3
"""Build the host simulator and serve its dashboard on localhost."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
from urllib.parse import parse_qs, urlsplit


DIRECTORY = Path(__file__).resolve().parent
ROOT = DIRECTORY.parent
TRACKS = ("hrc2026", "straight", "curve", "hexagon", "right90", "left90", "corner", "cross", "gap", "finish")
SIM_CONFIG = {
    "MOTOR_HARDWARE_ENABLED": "true",
    "MOTOR_PWMA_PIN": "18",
    "MOTOR_AIN1_PIN": "19",
    "MOTOR_AIN2_PIN": "21",
    "MOTOR_PWMB_PIN": "22",
    "MOTOR_BIN1_PIN": "23",
    "MOTOR_BIN2_PIN": "25",
    "MOTOR_STBY_PIN": "26",
    "SENSOR_HARDWARE_ENABLED": "true",
    "SENSOR_INPUT_MODE": "SensorInputMode::DIGITAL_DO",
    "SENSOR_PINS": "{{32,33,34,35,36}}",
    "SENSOR_CALIBRATION_CONFIRMED": "true",
    "SENSOR_DISCONNECT_BIAS_CONFIRMED": "true",
    "LINE_FOLLOW_STEER_TRIM": "0",
    "AUTO_LINE_MODE": "false",
    # The 2D model has no motor dead band, so no dead-band compensation either.
    "LINE_FF_START": "{{0,0,0,0}}",
    "LINE_FF_SUSTAIN": "{{0,0,0,0}}",
    "LEFT_MOTOR_SPEED_SCALE": "1.00f",
    "RIGHT_MOTOR_SPEED_SCALE": "1.00f",
    "MODE_BUTTON_ENABLED": "false",
    "RESERVED_ULTRASONIC_TRIG_PIN": "-1",
    "RESERVED_ULTRASONIC_ECHO_PIN": "-1",
}
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
}


def build(folder, *, firmware_motors=False):
    headers = ROOT / "include"
    for header in headers.glob("*.h"):
        (folder / header.name).write_bytes(header.read_bytes())
    config = (headers / "config.h").read_text(encoding="utf-8")
    # Use the default NodeMCU-32S pin map. Keep the virtual pin map for older checkouts.
    production_pins = "BOARD_S3" in config
    for name, value in SIM_CONFIG.items():
        if production_pins and name.endswith(("_PIN", "_PINS")):
            continue
        if firmware_motors and name in ("LINE_FOLLOW_STEER_TRIM", "LINE_FF_START", "LINE_FF_SUSTAIN"):
            continue
        config, count = re.subn(rf"(\b{name}\s*=\s*)[^;]+;", rf"\g<1>{value};", config)
        if count != 1:
            raise ValueError(f"Không tìm thấy đúng một khai báo {name} trong config.h")
    (folder / "config.h").write_text(config, encoding="utf-8")
    executable = folder / "robot"
    sources = ("main", "modes", "motor", "sensors", "pid", "line_follow", "tuning", "test_link")
    subprocess.run([
        "c++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-DCONFIG_IDF_TARGET_ESP32",
        "-I", str(folder), "-I", str(ROOT / "tests/host"), str(DIRECTORY / "robot.cpp"),
        *(str(ROOT / "src" / f"{source}.cpp") for source in sources), "-o", str(executable),
    ], check=True)
    return executable


def invoke(executable, *arguments):
    return subprocess.check_output([str(executable), *(str(value) for value in arguments)], timeout=15)


def run_arguments(query, config):
    values = parse_qs(query, max_num_fields=7)
    required = {"track", "kp", "kd", "speed"}
    optional = {"ki", "pivot", "bump"}
    if not required <= values.keys() or not values.keys() <= (required | optional) or any(len(v) != 1 for v in values.values()):
        raise ValueError("Cần chọn bài chạy và nhập KP, KD, PWM nền.")
    track, kp, kd, speed = (values[key][0] for key in ("track", "kp", "kd", "speed"))
    ki = values.get("ki", [str(config["ki"])])[0]
    pivot = values.get("pivot", [str(config["pivot"])])[0]
    bump = values.get("bump", [str(config["bump"])])[0]
    if track not in TRACKS:
        raise ValueError("Bài chạy không hợp lệ.")
    try:
        kp, ki, kd = float(kp), float(ki), float(kd)
        speed, pivot, bump = int(speed), int(pivot), int(bump)
    except ValueError:
        raise ValueError("KP, KI, KD phải là số và PWM phải là số nguyên.") from None
    if not all(math.isfinite(gain) and 0 <= gain <= 1000 for gain in (kp, ki, kd)):
        raise ValueError("KP, KI và KD phải nằm trong khoảng 0–1000.")
    if any(0 < gain < float.fromhex("0x1p-126") for gain in (kp, ki, kd)):
        raise ValueError("KP, KI hoặc KD quá nhỏ cho firmware. Nhập 0 hoặc tăng giá trị.")
    for label, pwm in (("PWM nền", speed), ("PIVOT", pivot), ("BUMP", bump)):
        if not 1 <= pwm <= config["maxSpeed"]:
            raise ValueError(f"{label} phải nằm trong khoảng 1–{config['maxSpeed']}.")
    return track, kp, ki, kd, speed, pivot, bump


def serve(executable, config, port):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, status, content_type, content):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def respond_json(self, status, data):
            self.respond(status, "application/json; charset=utf-8", data)

        def do_GET(self):
            request = urlsplit(self.path)
            if request.path == "/api/config":
                self.respond_json(200, json.dumps(config).encode())
            elif request.path == "/api/run":
                try:
                    arguments = run_arguments(request.query, config)
                except ValueError as error:
                    self.respond_json(400, json.dumps({"error": str(error)}).encode())
                    return
                try:
                    result = invoke(executable, *arguments)
                except (subprocess.SubprocessError, OSError) as error:
                    self.log_error("%s", error)
                    self.respond_json(500, json.dumps({"error": "Không chạy được firmware mô phỏng."}).encode())
                    return
                self.respond_json(200, result)
            elif request.path in ASSETS:
                filename, content_type = ASSETS[request.path]
                self.respond(200, content_type, (DIRECTORY / filename).read_bytes())
            else:
                self.send_error(404)

    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        print(f"Mở sa bàn tại http://127.0.0.1:{server.server_port}", flush=True)
        server.serve_forever()


def summarize_run(track, run):
    frames = run["frames"]
    last = frames[-1]
    has_checkpoint = bool(run["track"]["checkpoints"])
    passed = run["checkpointReached"] if has_checkpoint else False
    result = "Qua mốc" if passed else (last["stop"] or "STOP")
    max_err = max((abs(f["error"]) for f in frames), default=0.0)
    lost_frames = sum(1 for f in frames if f["line"] == "LINE_LOST")
    pivot_frames = sum(1 for f in frames if f["left"] * f["right"] < 0)
    gear_frames = sum(1 for f in frames if f.get("gear"))
    bump_frames = [f for f in frames if f.get("bump")]
    bump_pwm = ""
    if bump_frames:
        avg_pwms = [round((f["left"] + f["right"]) / 2) for f in bump_frames]
        bump_pwm = f"{min(avg_pwms)}..{max(avg_pwms)}"
    return {
        "track": track,
        "time_s": last["t"] / 1000.0,
        "distance_mm": last["distance"],
        "result": result,
        "passed": passed,
        "has_checkpoint": has_checkpoint,
        "max_err": max_err,
        "lost_frames": lost_frames,
        "pivot_frames": pivot_frames,
        "gear_frames": gear_frames,
        "bump_frames": len(bump_frames),
        "bump_pwm": bump_pwm,
        "last": last,
    }


def write_log(path, config, summaries):
    lines = [
        "# Log chạy giả lập Vòng loại HRC 2026",
        "",
        f"- Tham số: `KP={config['kp']}`, `KI={config['ki']}`, `KD={config['kd']}`, `SPD={config['speed']}`, `PIVOT={config['pivot']}`, `BUMP={config['bump']}`",
        "",
        f"- Độ trễ động cơ giả định {config.get('lag_ms', 0)} ms. Thời gian bao gồm cả pha hãm sau khi dừng.",
        "",
        "| Bài test | Thời gian (s) | Quãng đường (mm) | Kết quả | Sai số cực đại | Mất line (tick) | Pivot (tick) | Gear (tick) | Gờ giảm tốc (tick / PWM) |",
        "|---|---:|---:|---|---:|---:|---:|---:|---|",
    ]
    failures = []
    for s in summaries:
        bump_col = f"{s['bump_frames']} ({s['bump_pwm']})" if s["bump_frames"] else "0"
        lines.append(
            f"| `{s['track']}` | {s['time_s']:.2f} | {s['distance_mm']:.1f} | {s['result']} | "
            f"{s['max_err']:.2f} | {s['lost_frames']} | {s['pivot_frames']} | {s['gear_frames']} | {bump_col} |"
        )
        if not s["passed"]:
            last = s["last"]
            failures.append(
                f"- **`{s['track']}`**: dừng với `{s['result']}` tại `t={last['t']} ms`, "
                f"vị trí `({last['x']:.1f}, {last['y']:.1f}) mm`, `BITS={last['bits']}`, "
                f"`LINE={last['line']}`, `PWM=({last['left']}, {last['right']})`."
            )
    if failures:
        lines.extend(["", "## Chi tiết lỗi / trạng thái dừng", "", *failures])
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765, help="Cổng localhost (mặc định 8765)")
    parser.add_argument("--demo", action="store_true", help="Chạy các bài mẫu và in kết quả trong terminal")
    parser.add_argument("--log", help="Ghi báo cáo Markdown kết quả và lỗi giả lập khi chạy --demo")
    parser.add_argument("--motor-lag-ms", type=int, choices=range(1, 101), metavar="1..100",
                        help="Dùng với --demo để thử độ trễ động cơ và giữ FF, TRIM trong firmware")
    options = parser.parse_args()
    if options.motor_lag_ms and not options.demo:
        parser.error("--motor-lag-ms cần --demo")
    try:
        with tempfile.TemporaryDirectory(prefix="hustroy-sim-") as directory:
            executable = build(Path(directory), firmware_motors=bool(options.motor_lag_ms))
            config = json.loads(invoke(executable))
            if options.demo:
                config["lag_ms"] = options.motor_lag_ms or 0
                summaries = []
                for track in TRACKS:
                    run = json.loads(invoke(
                        executable, track, config["kp"], config["ki"], config["kd"],
                        config["speed"], config["pivot"], config["bump"], options.motor_lag_ms or 0,
                    ))
                    summary = summarize_run(track, run)
                    summaries.append(summary)
                    print(
                        f"{track:10} {summary['time_s']:5.2f} s  {summary['distance_mm']:7.1f} mm  "
                        f"{summary['result']:18} pivot={summary['pivot_frames']:3d} gear={summary['gear_frames']:3d} bump={summary['bump_frames']:3d}"
                    )
                if options.log:
                    write_log(options.log, config, summaries)
            else:
                serve(executable, config, options.port)
    except KeyboardInterrupt:
        pass
    except FileNotFoundError as error:
        if error.filename == "c++":
            parser.exit(1, "Cần trình biên dịch C++17 (c++). Trên macOS có thể cài với xcode-select --install.\n")
        raise


if __name__ == "__main__":
    main()
