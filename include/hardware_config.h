// =============================================================================
// hardware_config.h — Kiểm tra cấu hình GPIO NGAY LÚC BIÊN DỊCH.
// Các hàm constexpr dưới đây xác nhận chân cảm biến, nút và chân dự trữ là
// hợp lệ với ESP32 gốc và không trùng chân motor/LED. Sai thì static_assert
// báo lỗi và không build được, tránh cắm nhầm chân gây hỏng phần cứng.
// =============================================================================
#pragma once
#include "config.h"

// Chân có thể dùng làm output an toàn theo từng dòng chip ESP32.
constexpr bool hardwareOutputPinAllowed(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    // Goouuu-ESP32-S3: loại strapping (0, 3, 45, 46), native USB (19, 20),
    // Flash/Octal PSRAM (26..37), RGB onboard (38, 48), UART0 (43, 44).
    return pin == 1 || pin == 2 || (pin >= 4 && pin <= 18) ||
           pin == 21 || (pin >= 39 && pin <= 42) || pin == 47;
#else
    return pin == 4 || pin == 13 || pin == 14 || pin == 18 || pin == 19 ||
           pin == 21 || pin == 22 || pin == 23 || pin == 25 || pin == 26 ||
           pin == 27 || pin == 32 || pin == 33;
#endif
}
// Chân thuộc ADC1 (đọc analog được khi bật Wi-Fi/Bluetooth).
constexpr bool hardwareAdc1Pin(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    return pin == 1 || pin == 2 || (pin >= 4 && pin <= 10);
#else
    return pin == 32 || pin == 33 || pin == 34 || pin == 35 || pin == 36 || pin == 39;
#endif
}
// Chân này có đang được motor dùng không.
constexpr bool hardwareMotorUses(int pin) {
    return MOTOR_HARDWARE_ENABLED && (pin == MOTOR_PWMA_PIN || pin == MOTOR_AIN1_PIN ||
           pin == MOTOR_AIN2_PIN || pin == MOTOR_PWMB_PIN || pin == MOTOR_BIN1_PIN ||
           pin == MOTOR_BIN2_PIN || pin == MOTOR_STBY_PIN);
}
// Chân này có đang được giữ chỗ cho cảm biến siêu âm không.
constexpr bool hardwareFutureUses(int pin) {
    return pin >= 0 && (pin == RESERVED_ULTRASONIC_TRIG_PIN ||
                        pin == RESERVED_ULTRASONIC_ECHO_PIN);
}
// Kiểm tra 5 chân cảm biến: đúng kiểu (ADC1 nếu AO), không trùng nhau/trùng
// motor/LED/nút, ngưỡng nằm trong 1..4094.
constexpr bool hardwareSensorsValid() {
    if (SENSOR_INPUT_MODE != SensorInputMode::DIGITAL_DO &&
        SENSOR_INPUT_MODE != SensorInputMode::ANALOG_AO) return false;
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
        const int pin = SENSOR_PINS[i];
        if (pin < 0 || pin == STATUS_LED_PIN || hardwareMotorUses(pin) ||
            hardwareFutureUses(pin) || (MODE_BUTTON_ENABLED && pin == MODE_BUTTON_PIN)) return false;
        if (SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO ? !hardwareAdc1Pin(pin) :
            !(hardwareOutputPinAllowed(pin) || hardwareAdc1Pin(pin))) return false;
        if (SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO &&
            (SENSOR_ANALOG_THRESHOLDS[i] <= 0 || SENSOR_ANALOG_THRESHOLDS[i] >= SENSOR_ADC_MAX)) return false;
        for (std::size_t j = 0; j < i; ++j) if (pin == SENSOR_PINS[j]) return false;
    }
    return true;
}
// Kiểm tra chân nút chọn chế độ hợp lệ và không trùng chân khác.
constexpr bool hardwareButtonValid() {
    if (!hardwareOutputPinAllowed(MODE_BUTTON_PIN) || MODE_BUTTON_PIN == STATUS_LED_PIN ||
        hardwareMotorUses(MODE_BUTTON_PIN) || hardwareFutureUses(MODE_BUTTON_PIN)) return false;
    if (SENSOR_HARDWARE_ENABLED) {
        for (int pin : SENSOR_PINS) if (pin == MODE_BUTTON_PIN) return false;
    }
    return true;
}
// Kiểm tra chân giữ chỗ cho siêu âm (TRIG/ECHO) hợp lệ và không trùng.
constexpr bool hardwareReservationsValid() {
    const int pins[] = {RESERVED_ULTRASONIC_TRIG_PIN, RESERVED_ULTRASONIC_ECHO_PIN};
    if (pins[0] >= 0 && pins[0] == pins[1]) return false;
    for (int pin : pins) {
        if (pin < 0) continue;
        if ((!hardwareOutputPinAllowed(pin) && !hardwareAdc1Pin(pin)) ||
            pin == STATUS_LED_PIN || hardwareMotorUses(pin)) return false;
    }
    return RESERVED_ULTRASONIC_TRIG_PIN < 0 || hardwareOutputPinAllowed(RESERVED_ULTRASONIC_TRIG_PIN);
}
static_assert(!SENSOR_HARDWARE_ENABLED || hardwareSensorsValid(),
              "Sensor mode/pins/thresholds invalid or conflicting");
static_assert(!MODE_BUTTON_ENABLED || hardwareButtonValid(), "Mode button GPIO invalid/conflicting");
static_assert(hardwareReservationsValid(), "Future GPIO reservations invalid/conflicting");
#if !defined(CONFIG_IDF_TARGET_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32S3)
static_assert(!SENSOR_HARDWARE_ENABLED && !MODE_BUTTON_ENABLED,
              "Re-audit GPIO/ADC policy for this ESP32 variant");
#endif
