#!/usr/bin/env python3
"""Compile REAL firmware sources against host doubles. No hardware is accessed.

GPIO fixtures below exist ONLY in temporary host-test config copies. They are
NOT a physical/simulation wiring recommendation. Tests never access hardware.
Run: python3 tests/run_host_tests.py (requires a C++ compiler, e.g. macOS clang++).
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CONFIG = (ROOT / "include/config.h").read_text(encoding="utf-8")
FIXTURE = dict(zip(
    ["MOTOR_PWMA_PIN", "MOTOR_AIN1_PIN", "MOTOR_AIN2_PIN", "MOTOR_PWMB_PIN",
     "MOTOR_BIN1_PIN", "MOTOR_BIN2_PIN", "MOTOR_STBY_PIN"],
    [15, 16, 17, 11, 12, 13, 18],
))
CLASSIC_FIXTURE = dict(zip(
    ["MOTOR_PWMA_PIN", "MOTOR_AIN1_PIN", "MOTOR_AIN2_PIN", "MOTOR_PWMB_PIN",
     "MOTOR_BIN1_PIN", "MOTOR_BIN2_PIN", "MOTOR_STBY_PIN"],
    [18, 19, 21, 22, 23, 25, 26],
))
# Logic/integration expectations (ramp timing, exact duties) assume SPD 60 and no motor dead band.
IDEAL_MOTOR = {"BASE_SPEED": "60", "LINE_FF_START": "{{0,0,0,0}}", "LINE_FF_SUSTAIN": "{{0,0,0,0}}",
               "LEFT_MOTOR_SPEED_SCALE": "1.00f", "RIGHT_MOTOR_SPEED_SCALE": "1.00f"}


def configure(changes):
    # Legacy scenarios below exercise the complete five-eye array.
    changes = {"SENSOR5_DISABLED_4EYE_HOTFIX": "false", **changes}
    text = CONFIG
    for key, value in changes.items():
        text, count = re.subn(rf"({key} = )[^;]+;", rf"\g<1>{value};", text)
        assert count == 1, key
    return text


def build(folder, changes, expect_failure=False,
          error_text="Motor GPIOs unassigned, duplicated, reserved or unsafe",
          target="CONFIG_IDF_TARGET_ESP32S3"):
    # Mirror headers so quoted sibling config.h includes use this fixture too.
    # Otherwise hardware_config.h would silently read the locked production config.
    for header in (ROOT / "include").glob("*.h"):
        if header.name != "config.h":
            (folder / header.name).write_bytes(header.read_bytes())
    (folder / "config.h").write_text(configure(changes), encoding="utf-8")
    command = ["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
               f"-D{target}", "-I", str(folder),
               "-I", str(ROOT / "tests/host"), "-I", str(ROOT / "include"),
               str(ROOT / "src/motor.cpp"), str(ROOT / "src/main.cpp"),
               str(ROOT / "src/sensors.cpp"), str(ROOT / "src/pid.cpp"), str(ROOT / "src/modes.cpp"),
               str(ROOT / "src/tuning.cpp"), str(ROOT / "src/line_follow.cpp"), str(ROOT / "src/test_link.cpp"),
               str(ROOT / "tests/host/motor_test.cpp"), "-o", str(folder / "test")]
    result = subprocess.run(command, text=True, capture_output=True)
    if expect_failure:
        assert result.returncode != 0, "Unsafe configuration unexpectedly compiled"
        assert error_text in result.stderr, result.stderr
    else:
        assert result.returncode == 0, result.stderr


def main():
    with tempfile.TemporaryDirectory(prefix="hustroy-motor-tests-") as temporary:
        folder = Path(temporary)
        build(folder, {"SENSOR5_DISABLED_4EYE_HOTFIX": "true"}, target="CONFIG_IDF_TARGET_ESP32")
        subprocess.run([str(folder / "test"), "four-eye"], check=True)
        # Verify the actual enabled bench mapping too; no physical GPIO access.
        if "MOTOR_HARDWARE_ENABLED = true;" in CONFIG:
            build(folder, {})
            for scenario in ["driver", "arming"]:
                subprocess.run([str(folder / "test"), scenario], check=True)
            print("PASS: current bench config driver and arming", flush=True)
        # Exercise USB-only diagnostics even when the production bench config is enabled.
        # Logic/integration expectations (ramp timing, duties) are written for SPD 60.
        build(folder, {"MOTOR_HARDWARE_ENABLED": "false", **IDEAL_MOTOR})
        subprocess.run([str(folder / "test"), "disabled"], check=True)
        subprocess.run([str(folder / "test"), "logic"], check=True)
        # Manual-start behaviour; the automatic line mode has its own scenario below.
        enabled = {**FIXTURE, "MOTOR_HARDWARE_ENABLED": "true", "AUTO_LINE_MODE": "false",
                   "POWER_ON_LAUNCH_ENABLED": "false", **IDEAL_MOTOR}
        build(folder, enabled)
        for scenario in ["driver", "serial", "arming", "attach-a", "attach-b", "init-write",
                         "init-stop", "runtime-fault", "stop-fault", "brake-fault"]:
            subprocess.run([str(folder / "test"), scenario], check=True)
        for changes in [{"INVERT_LEFT_MOTOR": "true"}, {"INVERT_RIGHT_MOTOR": "true"},
                        {"LEFT_MOTOR_IS_CHANNEL_A": "false"},
                        {"LEFT_MOTOR_IS_CHANNEL_A": "false", "INVERT_LEFT_MOTOR": "true",
                         "INVERT_RIGHT_MOTOR": "true"}]:
            build(folder, {**enabled, **changes})
            subprocess.run([str(folder / "test"), "driver"], check=True)
        for name, changes in [
            ("unassigned", {**enabled, "MOTOR_AIN1_PIN": -1}),
            ("duplicate", {**enabled, "MOTOR_BIN2_PIN": 15}),
            ("psram", {**enabled, "MOTOR_BIN2_PIN": 35}),
            ("usb", {**enabled, "MOTOR_BIN2_PIN": 19}),
            ("boot-strap", {**enabled, "MOTOR_BIN2_PIN": 45}),
            ("status-led", {**enabled, "MOTOR_BIN2_PIN": 2}),
            ("uart", {**enabled, "MOTOR_BIN2_PIN": 43}),
        ]:
            build(folder, changes, expect_failure=True)
            print(f"PASS: compile rejects {name}", flush=True)

        sensor_config = {**enabled, "SENSOR_HARDWARE_ENABLED": "true",
                         "SENSOR_INPUT_MODE": "SensorInputMode::ANALOG_AO",
                         "SENSOR_PINS": "{{4,5,6,7,8}}",
                         # Host fixtures simulate low=1000/high=3000, so pin the
                         # threshold here instead of inheriting measured bench values.
                         "SENSOR_ANALOG_THRESHOLDS": "{{2048,2048,2048,2048,2048}}",
                         "SENSOR_CALIBRATION_CONFIRMED": "true",
                         "SENSOR_DISCONNECT_BIAS_CONFIRMED": "true",
                         "LINE_FOLLOW_STEER_TRIM": "0",
                         # These tests apply CAL= themselves and check GO is blocked without it.
                         "LINE_USE_BENCH_CALIBRATION": "false"}
        build(folder, {**sensor_config, "INVERT_LINE_SENSOR": "false",
                       "LINE_USE_BENCH_CALIBRATION": "true", "DEBUG_LOG_INTERVAL_MS": "250",
                       "SENSOR_ANALOG_THRESHOLDS": "{{2326,2322,572,2031,2343}}"})
        subprocess.run([str(folder / "test"), "system-default-line"], check=True)
        for name, changes in [
            ("analog", {}),
            ("digital", {"SENSOR_INPUT_MODE": "SensorInputMode::DIGITAL_DO",
                         "SENSOR_ANALOG_THRESHOLDS": "{{0,0,0,0,0}}"}),
            ("polarity", {"INVERT_LINE_SENSOR": "true"}),
            ("pid-sign", {"INVERT_PID_ERROR": "true"}),
        ]:
            build(folder, {**sensor_config, **changes})
            subprocess.run([str(folder / "test"), "system-follow"], check=True)
            if name == "analog":
                subprocess.run([str(folder / "test"), "system-tuning"], check=True)
            if name == "digital":
                subprocess.run([str(folder / "test"), "system-short-brake"], check=True)
            print(f"PASS: integrated {name}", flush=True)
        build(folder, {**sensor_config, "INVERT_LINE_SENSOR": "false",
                       "SENSOR_CALIBRATION_CONFIRMED": "false",
                       "SENSOR_DISCONNECT_BIAS_CONFIRMED": "false",
                       "SENSOR_ANALOG_THRESHOLDS": "{{265,291,284,325,550}}"})
        subprocess.run([str(folder / "test"), "system-right-line"], check=True)
        for name, changes in [
            ("calibration", {"SENSOR_CALIBRATION_CONFIRMED": "false"}),
            ("disconnect-bias", {"SENSOR_DISCONNECT_BIAS_CONFIRMED": "false"}),
            ("disabled-sensors", {"SENSOR_HARDWARE_ENABLED": "false"}),
        ]:
            build(folder, {**sensor_config, **changes})
            subprocess.run([str(folder / "test"), "system-gates"], check=True)
            print(f"PASS: RUN blocked by {name}", flush=True)
        build(folder, {**sensor_config, "AUTO_LINE_MODE": "true", "LINE_USE_BENCH_CALIBRATION": "true"})
        subprocess.run([str(folder / "test"), "system-auto-line"], check=True)
        build(folder, {**sensor_config, "SENSOR_INPUT_MODE": "SensorInputMode::DIGITAL_DO",
                       "SENSOR_ANALOG_THRESHOLDS": "{{0,0,0,0,0}}",
                       "AUTO_LINE_MODE": "false", "POWER_ON_LAUNCH_ENABLED": "true"})
        subprocess.run([str(folder / "test"), "system-power-on-launch"], check=True)
        build(folder, {**sensor_config, "MODE_BUTTON_ENABLED": "true", "MODE_BUTTON_PIN": 21})
        for scenario in ["system-button", "system-held-button"]:
            subprocess.run([str(folder / "test"), scenario], check=True)
        sensor_error = "Sensor mode/pins/thresholds invalid or conflicting"
        for name, changes, message in [
            ("sensor-mode", {"SENSOR_INPUT_MODE": "SensorInputMode::UNCONFIGURED"}, sensor_error),
            ("sensor-duplicate", {"SENSOR_PINS": "{{4,4,6,7,8}}"}, sensor_error),
            ("sensor-non-adc1", {"SENSOR_PINS": "{{11,5,6,7,8}}"}, sensor_error),
            ("sensor-motor-conflict", {"SENSOR_INPUT_MODE": "SensorInputMode::DIGITAL_DO",
                                       "SENSOR_PINS": "{{15,5,6,7,8}}"}, sensor_error),
            ("sensor-threshold", {"SENSOR_ANALOG_THRESHOLDS": "{{0,2048,2048,2048,2048}}"}, sensor_error),
            ("button-psram", {"MODE_BUTTON_ENABLED": "true", "MODE_BUTTON_PIN": 35}, "Mode button GPIO invalid/conflicting"),
            ("reserved-motor-conflict", {"RESERVED_ULTRASONIC_TRIG_PIN": 15}, "Future GPIO reservations invalid/conflicting"),
        ]:
            build(folder, {**sensor_config, **changes}, expect_failure=True, error_text=message)
            print(f"PASS: compile rejects {name}", flush=True)
        # Ensure legacy classic ESP32 target policy still builds cleanly.
        build(folder, {**CLASSIC_FIXTURE, "MOTOR_HARDWARE_ENABLED": "true",
                       "SENSOR_HARDWARE_ENABLED": "true",
                       "SENSOR_INPUT_MODE": "SensorInputMode::DIGITAL_DO",
                       "SENSOR_PINS": "{{32,33,34,35,36}}"},
              target="CONFIG_IDF_TARGET_ESP32")
        print("PASS: legacy ESP32 target compile check", flush=True)
    print("All host checks passed. Not an ESP32, Wokwi or physical motor test.")


if __name__ == "__main__":
    main()
