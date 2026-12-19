// =============================================================================
// config.h — TẤT CẢ thông số chỉnh tay của robot, sửa ở đây rồi nạp lại code:
// - Chân GPIO: LED, motor TB6612 (PWMA/AIN1/AIN2/PWMB/BIN1/BIN2/STBY), 5 cảm biến.
// - Tốc độ: MAX_SPEED, BASE_SPEED (lệnh 0..255), cờ đảo chiều motor.
// - Cảm biến: kiểu đọc AO/DO, ngưỡng nhị phân chẩn đoán, đảo cực.
// - PD bám line V5: KP/KD, trim, chu kỳ, giới hạn thời gian mỗi lượt.
// - Nút BOOT (GPIO0) bắt đầu đếm ngược rồi chạy LINE_FOLLOW.
// Các static_assert bên dưới chặn biên dịch nếu giá trị không hợp lệ.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "sensors.h"



constexpr uint8_t STATUS_LED_PIN = 2;
// GPIO2: ON 100ms, OFF 100ms, ON 100ms, OFF 700ms. No delay().
constexpr unsigned long STATUS_LED_PULSE_MS = 100;
constexpr unsigned long STATUS_LED_CYCLE_MS = 1000;
static_assert(STATUS_LED_PULSE_MS > 0 &&
              STATUS_LED_CYCLE_MS > 3 * STATUS_LED_PULSE_MS,
              "LED cycle must contain two pulses followed by a pause");

// PWM 8 bit: 0..255. These team starting values are NOT calibrated RPM.
constexpr int MAX_SPEED = 255; // Logical commands, scaled to 8 bits at the driver.
constexpr int BASE_SPEED = 185; // Tốc độ nền khi bám line (SPD).

// Power-on launch is enabled below. Use the pin definitions here for wiring.
// Disconnect VM during upload; lift wheels before ARM. Set false for USB-only diagnostics.
constexpr bool MOTOR_HARDWARE_ENABLED = true;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr bool BOARD_S3 = true;
#else
constexpr bool BOARD_S3 = false;
#endif
constexpr int MOTOR_PWMA_PIN = BOARD_S3 ? 15 : 25;
constexpr int MOTOR_AIN1_PIN = BOARD_S3 ? 16 : 22;
constexpr int MOTOR_AIN2_PIN = BOARD_S3 ? 17 : 27;
constexpr int MOTOR_PWMB_PIN = BOARD_S3 ? 11 : 19;
constexpr int MOTOR_BIN1_PIN = BOARD_S3 ? 12 : 21;
constexpr int MOTOR_BIN2_PIN = BOARD_S3 ? 13 : 4;
constexpr int MOTOR_STBY_PIN = BOARD_S3 ? 18 : 23;

// Left wheel uses TB6612 channel B (PWMB/BIN1/BIN2).
// Both channels use normal polarity. Positive B replaces negative B on c21 MOTOR=0,1,0.
constexpr bool LEFT_MOTOR_IS_CHANNEL_A = false;
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;
// Hệ số bù tốc độ từng bánh (1.00f = giữ nguyên; 1.80f = tăng +80% bánh trái, kẹp ±MAX_SPEED).
constexpr float LEFT_MOTOR_SPEED_SCALE = 1.80f;
constexpr float RIGHT_MOTOR_SPEED_SCALE = 1.00f;

constexpr uint8_t MOTOR_PWM_BITS = 8;
constexpr int MOTOR_PWM_MAX = (1 << MOTOR_PWM_BITS) - 1;
constexpr uint32_t MOTOR_PWM_FREQUENCY_HZ = 20000;
constexpr unsigned long MOTOR_TEST_TIMEOUT_MS = 10000; // User-requested manual pulse: 10 seconds.
constexpr unsigned long MOTOR_SHORT_BRAKE_MS = 250;
constexpr int RIGHT_LINE_TEST_PWM = 170;
constexpr unsigned long RIGHT_LINE_TEST_MAX_RUN_MS = 10000;
constexpr uint32_t SERIAL_BAUD = 115200;

static_assert((1UL << MOTOR_PWM_BITS) * MOTOR_PWM_FREQUENCY_HZ <= 40000000UL, "PWM exceeds 40 MHz clock budget");
static_assert(MAX_SPEED > 0 && MAX_SPEED <= 255, "MAX_SPEED must be 1..255");
static_assert(BASE_SPEED >= 0 && BASE_SPEED <= MAX_SPEED, "BASE_SPEED exceeds limit");
static_assert(MOTOR_TEST_TIMEOUT_MS > 0 && MOTOR_TEST_TIMEOUT_MS <= 10000,
              "Bench test timeout must be 1..10000 ms");
static_assert(MOTOR_SHORT_BRAKE_MS >= 50 && MOTOR_SHORT_BRAKE_MS <= 1000,
              "Short brake duration must be 50..1000 ms");
static_assert(RIGHT_LINE_TEST_PWM > 0 && RIGHT_LINE_TEST_PWM <= MAX_SPEED,
              "Right line test exceeds command range");
static_assert(RIGHT_LINE_TEST_MAX_RUN_MS > 0 && RIGHT_LINE_TEST_MAX_RUN_MS <= 10000,
              "Right line test timeout must be 1..10000 ms");
static_assert(MOTOR_PWM_FREQUENCY_HZ > 0 && MOTOR_PWM_FREQUENCY_HZ <= 100000,
              "TB6612 PWM must be at most 100 kHz");
static_assert(LEFT_MOTOR_SPEED_SCALE > 0.0f && LEFT_MOTOR_SPEED_SCALE <= 3.0f &&
              RIGHT_MOTOR_SPEED_SCALE > 0.0f && RIGHT_MOTOR_SPEED_SCALE <= 3.0f,
              "Motor speed scales must be in (0.0, 3.0]");

// TCRT5000 modules powered at 3V3. DO is LOW on white and HIGH on the line.
// Physical left-to-right input order on Goouuu-ESP32-S3 (all ADC1-safe): GPIO4, 5, 6, 7, 8.
constexpr bool SENSOR_HARDWARE_ENABLED = true;
constexpr SensorInputMode SENSOR_INPUT_MODE = SensorInputMode::DIGITAL_DO;
constexpr std::array<int, SENSOR_COUNT> SENSOR_PINS = BOARD_S3
    ? std::array<int, SENSOR_COUNT>{{4, 5, 6, 7, 8}}
    : std::array<int, SENSOR_COUNT>{{36, 35, 34, 32, 33}};
// Analog fallback thresholds for RIGHT_LINE. DO uses the module comparators.
constexpr std::array<int, SENSOR_COUNT> SENSOR_ANALOG_THRESHOLDS = {{2326, 2322, 572, 2031, 2343}};
// NodeMCU chay S1..S4, giu S3 o tam. Tat hotfix sau khi thay S5.
// Chi bat AO fallback khi da noi lai AO va hieu chuan rieng cho S5.
constexpr bool SENSOR5_DISABLED_4EYE_HOTFIX = false;
constexpr unsigned LIVE_SENSOR_COUNT = SENSOR_COUNT - (SENSOR5_DISABLED_4EYE_HOTFIX ? 1 : 0);
constexpr const char* FIRMWARE_ID = SENSOR5_DISABLED_4EYE_HOTFIX
    ? "line-follow-v5-hrc2026-c21-4eye" : "line-follow-v5-hrc2026-c21-5eye-8bit-CURVE-POS250-R40";
constexpr bool SENSOR5_USE_AO_FALLBACK = false;
constexpr int SENSOR5_AO_THRESHOLD = SENSOR_ANALOG_THRESHOLDS[SENSOR_COUNT - 1]; // 2343 (chỉnh nếu cần)
static_assert(!(SENSOR5_DISABLED_4EYE_HOTFIX && SENSOR5_USE_AO_FALLBACK),
              "Enable at most one S5 hotfix mode");
constexpr uint8_t SENSOR_ADC_BITS = 12;
constexpr int SENSOR_ADC_MAX = (1 << SENSOR_ADC_BITS) - 1;
// False: raw HIGH / above-threshold is provisionally active. True reverses it.
constexpr bool INVERT_LINE_SENSOR = false;
// Both confirmations are required before GO/RUN can move the wheels.
constexpr bool SENSOR_CALIBRATION_CONFIRMED = true;
// GPIO34..39 have no internal pull resistors; floating inputs are unsafe.
// Disconnect/bias behaviour (unplug each sensor while watching RAW) has NOT been
// verified yet. Do that test before trusting a floor run.
constexpr bool SENSOR_DISCONNECT_BIAS_CONFIRMED = true;
constexpr bool INVERT_PID_ERROR = false;

// Gains in duty per sensor pitch and duty per sensor pitch/s.
// 27/11 floor runs at SPD 90: KP=34/KD=0.45 oscillated (line at an outer eye 60% of the time,
// 123 line losses); KP=20/KD=1.2 stalled with the line at S5 (outer wheel ~74, inner ~0).
constexpr float PID_KP = 26.0f;
constexpr float PID_KI = 1.5f;
constexpr float PID_KD = 3.0f;
constexpr float PID_INTEGRAL_LIMIT = 2.0f; // Error * seconds, up to 6 PWM at the default Ki.
// Motor dead band (FF=), order L+, L-, R+, R-: minimum duty while a wheel starts (first 60 ms)
// and while it keeps turning. ASSUMED for N20 on 4xAA, not measured: replace with MOTOR_TEST
// values (lowest BOTH n that moves the robot on the floor). Reverse values <= LINE_REVERSE_PWM_LIMIT.
constexpr std::array<int, 4> LINE_FF_START = {{85, 75, 85, 75}};
constexpr std::array<int, 4> LINE_FF_SUSTAIN = {{65, 60, 65, 60}};
constexpr int LINE_FOLLOW_STEER_TRIM = 0;
// Forward command pair for this wiring: SET 250 40.
// The left polarity is now corrected at the driver. Keep manual SET in raw PWM.
constexpr int STRAIGHT_LEFT_PWM = 250;
constexpr int STRAIGHT_RIGHT_PWM = 40;
static_assert(STRAIGHT_RIGHT_PWM > 0 && STRAIGHT_RIGHT_PWM <= STRAIGHT_LEFT_PWM &&
              STRAIGHT_LEFT_PWM <= MAX_SPEED);
constexpr unsigned LINE_PERIOD_US = 5000;
constexpr unsigned LINE_STALE_US = 50000;
constexpr unsigned LINE_LOSS_LIMIT_US = 3000000;
constexpr unsigned LINE_AMBIGUITY_LIMIT_US = 80000;
constexpr unsigned LINE_SETTLE_US = 80000;
constexpr unsigned LINE_PRIMARY_SEARCH_US = 380000;
constexpr unsigned LINE_DO_EDGE_SEARCH_US = 750000;
constexpr unsigned LINE_DO_GAP_BRIDGE_US = 75000;
constexpr unsigned LINE_DO_CENTER_GAP_BRIDGE_US = 45000;
// Only bridge after sustained narrow-line tracking. Distance is estimated from PWM.
constexpr unsigned LINE_STABLE_APPROACH_US = 200000;
constexpr unsigned LINE_STRAIGHT_BRIDGE_MAX_US = 3000000;
constexpr float LINE_STRAIGHT_BRIDGE_MM = 115.0f;
constexpr float LINE_DARK_FINISH_MM = 125.0f;
constexpr unsigned LINE_MAP_BRIDGE_US = 75000; // Maximum continuous map guidance after leaving START.
constexpr unsigned LINE_REACQUIRE_SAMPLES = 3;
constexpr int LINE_SEARCH_PWM_LIMIT = 215;
constexpr int LINE_REVERSE_PWM_LIMIT = 150;
constexpr int LINE_LEFT_INNER_PWM = 5; // Forward duty for the inside wheel in tight left turns.
constexpr int LINE_STEERING_HEADROOM_PWM = 115;
constexpr unsigned LINE_STRAIGHT_BOOST_DELAY_US = 200000;
constexpr int LINE_STRAIGHT_BOOST_PWM = 35;
constexpr float LINE_STRAIGHT_BOOST_RATE = 200.0f;
constexpr unsigned LINE_FINISH_MARKER_MIN_RUN_US = 4000000;
constexpr float LINE_FINISH_MARKER_MIN_TRAVEL = 220.0f;
constexpr unsigned LINE_FINISH_MARKER_US = 60000;
constexpr int LINE_PIVOT_PWM = 130;             // Tốc độ cua 90° / bánh răng R18.2 (PIVOT=).
constexpr int LINE_BUMP_PWM = 105;              // Tốc độ giảm khi leo 3 gờ giảm tốc (BUMP=).
constexpr unsigned LINE_BUMP_HOLD_US = 1200000; // Giữ tốc độ leo gờ 1.2 s (qua cả 3 gờ cách 100 mm).
constexpr unsigned LINE_BUMP_CROSS_US = 50000;  // Vượt xung 11111 ngắn <= 50 ms khi qua gờ 18 mm.
constexpr int LINE_CORNER_PROBE_PWM = 90; // Hãm ngay khi thấy nhánh hoặc góc vuông.
constexpr unsigned LINE_GEAR_FLIP_WINDOW_US = 700000; // Cửa sổ 0.7 s nhận biết đảo chiều cua liên tiếp.
constexpr unsigned LINE_GEAR_HOLD_US = 1200000;       // Giữ chế độ bánh răng 1.2 s sau mỗi nhịp đảo cua.
constexpr unsigned LINE_GEAR_EXIT_STRAIGHT_US = 300000; // Ra đoạn thẳng êm 0.3 s thì thoát chế độ bánh răng.
constexpr unsigned LINE_FINISH_BOX_MIN_RUN_US = 6000000;
constexpr float LINE_FINISH_BOX_MIN_TRAVEL = 340.0f;
constexpr unsigned LINE_FINISH_BOX_APPROACH_US = 220000;
constexpr unsigned LINE_FINISH_BOX_BLANK_US = 3000000;
constexpr unsigned LINE_FINISH_BOX_DECEL_US = 100000;
constexpr int LINE_FINISH_BOX_PARK_PWM = 115;
constexpr unsigned LINE_START_LAUNCH_LIMIT_US = 1000000;
constexpr int LINE_START_LAUNCH_PWM = 125;
constexpr unsigned LINE_FINISH_APPROACH_HOLD_US = 150000;
constexpr unsigned LINE_FINISH_BORDER_HOLD_US = 45000;
constexpr unsigned LINE_FINISH_R500_ARC_US = 800000;
constexpr unsigned LINE_FINISH_TOP_STRAIGHT_US = 350000;
constexpr unsigned LINE_FINISH_FINAL_TURN_US = 55000;
constexpr float LINE_EDGE_REVERSE_ENTER = 1.55f;
constexpr float LINE_EDGE_REVERSE_EXIT = 1.25f;
constexpr float LINE_DERIVATIVE_TAU_S = 0.035f;
constexpr int LINE_MIN_CONTRAST_ADC = 80;
constexpr float LINE_MIN_PEAK = 0.14f;
constexpr float LINE_MIN_MASS = 0.21f;
constexpr unsigned long CONTROL_PERIOD_MS = 20;
constexpr unsigned long CONTROL_MAX_GAP_MS = 100;
constexpr unsigned long DEBUG_LOG_INTERVAL_MS = 250;
constexpr unsigned int LINE_START_VALID_SAMPLES = 3;
constexpr unsigned long LINE_FOLLOW_MAX_RUN_MS = 120000; // 120 s lap budget per RUN

// TỰ BÁM LINE (không cần laptop): AUTO_LINE_START_DELAY_MS sau khi cấp điện, xe vào
// LINE_FOLLOW, ARM và tự GO mỗi khi thấy line gần giữa liên tục AUTO_LINE_DETECT_SAMPLES
// mẫu (5 ms/mẫu). Mất line/giao lộ/hết giờ -> dừng rồi chờ line lại. Lỗi cảm biến/motor,
// nhấn BOOT hoặc gõ bất kỳ phím Serial nào -> tắt chế độ tự động. BOOT nhấn-thả bật lại.
// false: BOOT chỉ đếm ngược rồi GO một lượt như bản V5 r2.
constexpr bool AUTO_LINE_MODE = false;
constexpr unsigned long AUTO_LINE_START_DELAY_MS = 3000;
constexpr unsigned int AUTO_LINE_DETECT_SAMPLES = 20;
// Chờ nhấn BOOT để kiểm tra chiều bánh trước khi chạy.
constexpr bool POWER_ON_LAUNCH_ENABLED = false;
constexpr unsigned long POWER_ON_LAUNCH_DELAY_MS = 1500;
// true: dùng profile CAL đo trên xe ngày 26/11 (LINE_BENCH_CALIBRATION) ngay khi khởi động,
// để GO không cần lệnh CAL=. Profile đã SAVE trong NVS vẫn được ưu tiên.
constexpr bool LINE_USE_BENCH_CALIBRATION = true;

constexpr bool MODE_BUTTON_ENABLED = false;
constexpr int MODE_BUTTON_PIN = -1; // unassigned
constexpr unsigned long MODE_BUTTON_DEBOUNCE_MS = 30;
constexpr bool BOOT_START_BUTTON_ENABLED = true;
constexpr int BOOT_START_BUTTON_PIN = 0; // Onboard ESP32 BOOT button (GPIO0, active LOW)
constexpr unsigned long BOOT_START_COUNTDOWN_MS = 1500;
// Reservations only, never initialized here. The optional test radios use onboard hardware.
constexpr int RESERVED_ULTRASONIC_TRIG_PIN = -1; // unassigned
constexpr int RESERVED_ULTRASONIC_ECHO_PIN = -1; // unassigned

static_assert(SENSOR_ADC_BITS == 12, "Threshold interface uses 12-bit ADC counts");
static_assert(CONTROL_PERIOD_MS >= 5 && CONTROL_PERIOD_MS <= 100,
              "Control period must be 5..100 ms");
static_assert(CONTROL_MAX_GAP_MS > CONTROL_PERIOD_MS && CONTROL_MAX_GAP_MS <= 1000,
              "Control stale limit must exceed period and be at most 1000 ms");
static_assert(DEBUG_LOG_INTERVAL_MS >= 100, "Do not flood the serial control loop");
static_assert(LINE_START_VALID_SAMPLES > 0, "Require valid frames before RUN");
static_assert(LINE_FOLLOW_MAX_RUN_MS > 0 && LINE_FOLLOW_MAX_RUN_MS <= 120000,
              "Initial line trials must be finite: 1..120000 ms per RUN");
static_assert(AUTO_LINE_START_DELAY_MS >= 1000 && AUTO_LINE_START_DELAY_MS <= 10000,
              "Auto line start delay must be 1..10 s so hands can leave the robot");
static_assert(AUTO_LINE_DETECT_SAMPLES >= LINE_START_VALID_SAMPLES && AUTO_LINE_DETECT_SAMPLES <= 100,
              "Auto line detection needs LINE_START_VALID_SAMPLES..100 samples");
static_assert(PID_KP >= 0 && PID_KI >= 0 && PID_KD >= 0 && PID_INTEGRAL_LIMIT > 0,
              "PID gains must be nonnegative and integral limit positive");
static_assert(LINE_PERIOD_US > 0 && LINE_PERIOD_US < LINE_STALE_US &&
              LINE_PRIMARY_SEARCH_US < LINE_LOSS_LIMIT_US && LINE_REACQUIRE_SAMPLES > 0 &&
              LINE_SEARCH_PWM_LIMIT > 0 && LINE_REVERSE_PWM_LIMIT > 0 &&
              LINE_STEERING_HEADROOM_PWM >= 0 && LINE_EDGE_REVERSE_EXIT >= 0 &&
              LINE_EDGE_REVERSE_EXIT <= LINE_EDGE_REVERSE_ENTER && LINE_DERIVATIVE_TAU_S >= 0,
              "Invalid line timing, steering or recovery limits");
static_assert(LINE_DO_CENTER_GAP_BRIDGE_US > 0 && LINE_DO_CENTER_GAP_BRIDGE_US < LINE_DO_GAP_BRIDGE_US &&
              LINE_DO_GAP_BRIDGE_US < LINE_PRIMARY_SEARCH_US &&
              LINE_PRIMARY_SEARCH_US < LINE_DO_EDGE_SEARCH_US &&
              LINE_DO_EDGE_SEARCH_US < LINE_LOSS_LIMIT_US,
              "Leave time for gap bridging and secondary search after a digital edge");
static_assert(LINE_STRAIGHT_BOOST_DELAY_US >= 100000 && LINE_STRAIGHT_BOOST_PWM >= 0 &&
              LINE_STRAIGHT_BOOST_RATE > 0.0f,
              "Invalid straightaway boost settings");
static_assert(LINE_FINISH_MARKER_US > 0 && LINE_FINISH_MARKER_US <= LINE_AMBIGUITY_LIMIT_US &&
              LINE_FINISH_BOX_BLANK_US > LINE_DO_CENTER_GAP_BRIDGE_US &&
              LINE_FINISH_BOX_DECEL_US < LINE_FINISH_BOX_BLANK_US &&
              LINE_FINISH_BOX_BLANK_US <= LINE_LOSS_LIMIT_US,
              "Invalid finish zone timing settings");
static_assert(LINE_PIVOT_PWM > 0 && LINE_PIVOT_PWM <= LINE_SEARCH_PWM_LIMIT && LINE_PIVOT_PWM <= MAX_SPEED,
              "Invalid LINE_PIVOT_PWM");
static_assert(LINE_BUMP_PWM > 0 && LINE_BUMP_PWM <= MAX_SPEED, "Invalid LINE_BUMP_PWM");
static_assert(LINE_BUMP_HOLD_US >= 300000 && LINE_BUMP_CROSS_US > 0 &&
              LINE_BUMP_CROSS_US < LINE_FINISH_MARKER_US &&
              LINE_BUMP_CROSS_US < LINE_AMBIGUITY_LIMIT_US,
              "Invalid speed bump timing settings");
static_assert(LINE_CORNER_PROBE_PWM > 0 && LINE_CORNER_PROBE_PWM <= MAX_SPEED,
              "Invalid corner probe duty");
static_assert(LINE_GEAR_FLIP_WINDOW_US >= 200000 && LINE_GEAR_HOLD_US >= 400000 &&
              LINE_GEAR_EXIT_STRAIGHT_US >= 100000,
              "Invalid gear detection timing settings");
static_assert(LINE_LEFT_INNER_PWM > 0 && LINE_LEFT_INNER_PWM < LINE_SEARCH_PWM_LIMIT &&
              LINE_LEFT_INNER_PWM < MAX_SPEED, "Inner wheel duty must leave room for the outside wheel");
static_assert(LINE_FOLLOW_STEER_TRIM >= -30 && LINE_FOLLOW_STEER_TRIM <= 30,
              "Steer trim must be -30..30");
static_assert(!BOOT_START_BUTTON_ENABLED ||
              (BOOT_START_BUTTON_PIN == 0 && BOOT_START_COUNTDOWN_MS >= 500 && BOOT_START_COUNTDOWN_MS <= 5000),
              "Onboard BOOT start button must use GPIO0 with 500..5000 ms countdown");
static_assert(LINE_START_LAUNCH_LIMIT_US >= 400000 &&
              LINE_START_LAUNCH_PWM > 0 && LINE_START_LAUNCH_PWM <= MAX_SPEED &&
              LINE_FINISH_BORDER_HOLD_US < LINE_FINISH_APPROACH_HOLD_US,
              "Invalid start-box launch or finish-border settings");
static_assert(!POWER_ON_LAUNCH_ENABLED ||
              (POWER_ON_LAUNCH_DELAY_MS >= 1000 && POWER_ON_LAUNCH_DELAY_MS <= 10000),
              "Power-on launch delay must be 1..10 s so hands can leave the robot");
