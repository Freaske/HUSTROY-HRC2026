#pragma once
#include <Arduino.h>

#if defined(CONFIG_IDF_TARGET_ESP32S3)
// 2 chan GPIO trong tren Goouuu-ESP32-S3 (khong trung chan motor/cam bien).
constexpr uint8_t ENC_LEFT_PIN  = 9;
constexpr uint8_t ENC_RIGHT_PIN = 10;
#else
constexpr uint8_t ENC_LEFT_PIN = 16;
constexpr uint8_t ENC_RIGHT_PIN = 17;
#endif

// Chinh lai theo dong co va banh xe thuc te cua doi (xem docs/encoder.vi.md).
constexpr float ENC_PULSES_PER_REV  = 20.0f;   // So xung / 1 vong banh xe (PPR)
constexpr float WHEEL_DIAMETER_M    = 0.043f;  // Duong kinh banh xe (m), VD: 43mm = 0.043
constexpr float WHEEL_CIRCUMFERENCE = 3.14159265f * WHEEL_DIAMETER_M;
constexpr unsigned long SPEED_DT_MS = 100;     // Chu ky tinh van toc (ms)

struct WheelVelocity {
    float leftMs  = 0.0f; // m/s
    float rightMs = 0.0f; // m/s
    float leftRpm = 0.0f; // RPM
    float rightRpm = 0.0f; // RPM
};

namespace wheel_speed_detail {
inline volatile uint32_t leftTicks  = 0;
inline volatile uint32_t rightTicks = 0;
inline unsigned long lastSampleAt   = 0;
inline WheelVelocity current{};

#ifdef ARDUINO_ARCH_ESP32
static void IRAM_ATTR onLeftTick()  { leftTicks++; }
static void IRAM_ATTR onRightTick() { rightTicks++; }
#endif
} // namespace wheel_speed_detail

inline void wheelSpeedInit() {
#ifdef ARDUINO_ARCH_ESP32
    pinMode(ENC_LEFT_PIN, INPUT_PULLUP);
    pinMode(ENC_RIGHT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_LEFT_PIN), wheel_speed_detail::onLeftTick, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_PIN), wheel_speed_detail::onRightTick, RISING);
#endif
    wheel_speed_detail::lastSampleAt = millis();
}

inline void wheelSpeedUpdate(unsigned long now) {
    const unsigned long dt = now - wheel_speed_detail::lastSampleAt;
    if (dt < SPEED_DT_MS) return;

#ifdef ARDUINO_ARCH_ESP32
    noInterrupts();
    const uint32_t cL = wheel_speed_detail::leftTicks;  wheel_speed_detail::leftTicks  = 0;
    const uint32_t cR = wheel_speed_detail::rightTicks; wheel_speed_detail::rightTicks = 0;
    interrupts();
#else
    const uint32_t cL = 0;
    const uint32_t cR = 0;
#endif

    const float dtSec = dt / 1000.0f;
    const float revL  = cL / ENC_PULSES_PER_REV;
    const float revR  = cR / ENC_PULSES_PER_REV;

    wheel_speed_detail::current.leftRpm  = (revL / dtSec) * 60.0f;
    wheel_speed_detail::current.rightRpm = (revR / dtSec) * 60.0f;
    wheel_speed_detail::current.leftMs   = (revL * WHEEL_CIRCUMFERENCE) / dtSec;
    wheel_speed_detail::current.rightMs  = (revR * WHEEL_CIRCUMFERENCE) / dtSec;
    wheel_speed_detail::lastSampleAt = now;
}

inline WheelVelocity wheelSpeedGet() {
    return wheel_speed_detail::current;
}
