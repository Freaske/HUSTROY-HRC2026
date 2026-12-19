// =============================================================================
// sensors.cpp — Đọc và diễn giải 5 cảm biến dò line (TCRT5000, chân AO/DO).
// - sensorsInit(): cấu hình 5 chân ADC (12 bit, 11 dB) hoặc digital.
// - sensorsRead(): đọc giá trị thô, so ngưỡng -> bit 0/1 cho từng mắt.
// - analyzeSensorPattern(): từ 5 bit tính vị trí line (-2 trái .. +2 phải) và
//   trạng thái: thấy line / mất line / ngã tư / không hợp lệ.
// Phần diễn giải không gọi phần cứng nên kiểm thử được trên máy tính.
// =============================================================================
#include <Arduino.h>
#include "sensors.h"
#include "hardware_config.h"

namespace {
bool ready = false;
}

// Phân tích 5 bit "mắt nào đang thấy line": tính vị trí trung bình (-2..+2),
// hướng lệch (LEFT/RIGHT/FORWARD) và phát hiện mất line, ngã tư, hoặc nhiều
// vùng line tách rời (không hợp lệ).
SensorFrame analyzeSensorPattern(const std::array<bool, SENSOR_COUNT>& active) {
    // Attribution: Line_Follower.zip, src/main.cpp and sensor_logic_backup.txt.
    SensorFrame frame;
    frame.active = active;
    if (SENSOR5_DISABLED_4EYE_HOTFIX) frame.active.back() = false;
    frame.valid = true;
    int sum = 0;
    int first = -1;
    int last = -1;
    for (std::size_t i = 0; i < LIVE_SENSOR_COUNT; ++i) {
        if (!active[i]) continue;
        sum += static_cast<int>(i) - 2;
        ++frame.activeCount;
        if (first < 0) first = static_cast<int>(i);
        last = static_cast<int>(i);
    }
    frame.allActive = frame.activeCount == LIVE_SENSOR_COUNT;
    if (frame.activeCount == 0) {
        frame.state = LineState::LINE_LOST;
        frame.direction = LineDirection::LOST;
    } else {
        frame.position = static_cast<float>(sum) / frame.activeCount;
        if (frame.allActive || (active.front() && active[LIVE_SENSOR_COUNT - 1])) {
            // Preserve backup's conservative outer-both intersection rule.
            frame.state = LineState::INTERSECTION;
            frame.direction = LineDirection::INTERSECTION;
        } else if (last - first + 1 != frame.activeCount) {
            // Multiple separated patches cannot be treated as one centered line.
            frame.valid = false;
        } else {
            frame.state = LineState::LINE_DETECTED;
            frame.direction = frame.position < 0 ? LineDirection::LEFT :
                              frame.position > 0 ? LineDirection::RIGHT : LineDirection::FORWARD;
        }
    }
    return frame;
}

// Chuyển 5 giá trị thô thành bit (so với ngưỡng, có thể đảo cực), rồi gọi
// analyzeSensorPattern(). Giá trị thô ngoài phạm vi -> rawAvailable = false.
// Nếu chưa xác nhận hiệu chuẩn thì frame luôn INVALID (không được dùng để chạy).
SensorFrame interpretSensorRaw(const std::array<int, SENSOR_COUNT>& raw,
                              SensorInputMode mode,
                              const std::array<int, SENSOR_COUNT>& thresholds,
                              bool invert, bool calibrationConfirmed) {
    SensorFrame frame;
    frame.raw = raw;
    if (mode != SensorInputMode::DIGITAL_DO && mode != SensorInputMode::ANALOG_AO) return frame;
    std::array<bool, SENSOR_COUNT> active{};
    for (std::size_t i = 0; i < LIVE_SENSOR_COUNT; ++i) {
        if (raw[i] < 0 || raw[i] > (mode == SensorInputMode::DIGITAL_DO ? 1 : SENSOR_ADC_MAX)) return frame;
        if (mode == SensorInputMode::ANALOG_AO && (thresholds[i] <= 0 || thresholds[i] >= SENSOR_ADC_MAX)) return frame;
        const bool high = mode == SensorInputMode::DIGITAL_DO ? raw[i] == 1 : raw[i] >= thresholds[i];
        active[i] = invert ? !high : high;
    }
    frame = analyzeSensorPattern(active);
    frame.raw = raw;
    frame.rawAvailable = true;
    if (!calibrationConfirmed) {
        // Keep raw and provisional bits/position for calibration, never use to drive.
        frame.valid = false;
        frame.state = LineState::INVALID;
        frame.direction = LineDirection::INVALID;
    }
    return frame;
}

// Cấu hình 5 chân cảm biến (INPUT, không pull-up; ADC 12 bit, suy hao 11 dB).
// Nếu cấu hình trong config.h sai/tắt thì in cảnh báo và không đọc cảm biến.
void sensorsInit() {
#ifdef ARDUINO_BOARD
    constexpr const char* board = ARDUINO_BOARD;
#else
    constexpr const char* board = "N/A";
#endif
    const bool analog = SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO;
    const bool digital = SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO;
    Serial.printf("SENSORS BOARD=%s INPUT=%s S1=GPIO%d S2=GPIO%d S3=GPIO%d S4=GPIO%d S5=GPIO%d",
                  board, analog ? "ANALOG_AO" : digital ? "DIGITAL_DO" : "UNCONFIGURED",
                  SENSOR_PINS[0], SENSOR_PINS[1], SENSOR_PINS[2], SENSOR_PINS[3], SENSOR_PINS[4]);
    if (analog) {
        Serial.printf(" ADC=%u-bit ATTEN=11dB ACTIVE_IF=RAW%sTHR\n",
                      static_cast<unsigned int>(SENSOR_ADC_BITS), INVERT_LINE_SENSOR ? "<" : ">=");
    } else if (digital) {
        Serial.printf(" THR=N/A ACTIVE_IF=DIG=%s\n", INVERT_LINE_SENSOR ? "LOW" : "HIGH");
    } else {
        Serial.println("");
    }
    if (!SENSOR_HARDWARE_ENABLED || !hardwareSensorsValid()) {
        Serial.println("SENSORS DISABLED: confirm AO/DO, GPIOs and safe signal voltages in config.h.");
        return;
    }
    for (unsigned i = 0; i < LIVE_SENSOR_COUNT; ++i) pinMode(SENSOR_PINS[i], INPUT); // No phantom pullups on GPIO34..39.
    if (analog) {
        analogReadResolution(SENSOR_ADC_BITS);
        for (unsigned i = 0; i < LIVE_SENSOR_COUNT; ++i) analogSetPinAttenuation(SENSOR_PINS[i], ADC_11db);
    } else if (SENSOR5_USE_AO_FALLBACK && !SENSOR5_DISABLED_4EYE_HOTFIX) {
        analogReadResolution(SENSOR_ADC_BITS);
        analogSetPinAttenuation(SENSOR_PINS[SENSOR_COUNT - 1], ADC_11db);
        Serial.printf("SENSORS HOTFIX: S5 using AO fallback (THR=%d).\n", SENSOR5_AO_THRESHOLD);
    } else if (SENSOR5_DISABLED_4EYE_HOTFIX) {
        Serial.println("SENSORS HOTFIX: S5 disabled (4-eye S1..S4 mode).");
    }
    ready = true;
    Serial.println("SENSORS: raw reads ready; LINE_FOLLOW additionally requires confirmed calibration/bias.");
}

// Trả về true nếu cảm biến đã được cấu hình để đọc (chưa nói gì về hiệu chuẩn).
bool sensorsIsReady() { return ready; }

// Đọc một khung dữ liệu từ 5 cảm biến tại thời điểm now (ms) và diễn giải nó.
// Cảm biến chưa sẵn sàng thì trả về frame INVALID.
SensorFrame sensorsRead(unsigned long now) {
    SensorFrame frame;
    if (ready) {
        std::array<int, SENSOR_COUNT> raw{};
        if (SENSOR5_DISABLED_4EYE_HOTFIX && INVERT_LINE_SENSOR) raw.back() = 1;
        for (std::size_t i = 0; i < LIVE_SENSOR_COUNT; ++i) {
            if (i == SENSOR_COUNT - 1 && SENSOR5_USE_AO_FALLBACK &&
                       SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO) {
                const int a = analogRead(SENSOR_PINS[i]);
                const int b = analogRead(SENSOR_PINS[i]);
                const int c = analogRead(SENSOR_PINS[i]);
                const int adc = std::max(std::min(a, b), std::min(std::max(a, b), c));
                const bool isBlack = adc >= SENSOR5_AO_THRESHOLD;
                raw[i] = (isBlack != INVERT_LINE_SENSOR) ? 1 : 0;
            } else if (SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO) {
                raw[i] = analogRead(SENSOR_PINS[i]);
            } else {
                const int a = digitalRead(SENSOR_PINS[i]);
                const int b = digitalRead(SENSOR_PINS[i]);
                const int c = digitalRead(SENSOR_PINS[i]);
                if ((a == 0 || a == 1) && (b == 0 || b == 1) && (c == 0 || c == 1)) {
                    raw[i] = (a + b + c) >= 2 ? 1 : 0;
                } else {
                    raw[i] = a;
                }
            }
        }
        frame = interpretSensorRaw(raw, SENSOR_INPUT_MODE, SENSOR_ANALOG_THRESHOLDS,
                                   INVERT_LINE_SENSOR, SENSOR_CALIBRATION_CONFIRMED);
    }
    frame.sampledAt = now;
    return frame;
}

// Đổi trạng thái line thành chuỗi để in ra Serial.
const char* lineStateName(LineState state) {
    switch (state) {
        case LineState::LINE_DETECTED: return "LINE_DETECTED";
        case LineState::LINE_LOST: return "LINE_LOST";
        case LineState::INTERSECTION: return "INTERSECTION";
        default: return "INVALID";
    }
}
// Đổi hướng lệch line thành chuỗi để in ra Serial.
const char* lineDirectionName(LineDirection direction) {
    switch (direction) {
        case LineDirection::LEFT: return "LEFT";
        case LineDirection::RIGHT: return "RIGHT";
        case LineDirection::FORWARD: return "FORWARD";
        case LineDirection::INTERSECTION: return "INTERSECTION";
        case LineDirection::LOST: return "LOST";
        default: return "INVALID";
    }
}
