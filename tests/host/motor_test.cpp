#include <Arduino.h>
#include <cassert>
#include <climits>
#include <iostream>
#include <map>
#include "config.h"
#include "motor.h"
#include "modes.h"
#include "line_follow.h"
#include "pid.h"
#include <cmath>
#include <limits>

void setup();
void loop();

FakeSerial Serial;
unsigned long nowMs = 0;
std::map<int, int> levels;
std::map<int, int> modes;
std::map<int, uint32_t> duties;
int attachCalls = 0;
int writeCalls = 0;
int failAttachAt = -1;
int failWriteAt = -1;
std::map<int, int> rawInputs;

unsigned long micros() { return nowMs * 1000; }
unsigned long millis() { return nowMs; }
int gpio_set_level(int pin, unsigned int value) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    assert(pin >= 0 && pin <= 48);
#else
    assert(pin >= 0 && pin <= 33);
#endif
    levels[pin] = static_cast<int>(value);
    return 0;
}
void pinMode(int pin, int mode) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    assert(pin >= 0 && pin <= 48);
#else
    assert(pin >= 0 && pin <= 39);
#endif
    if (mode == OUTPUT && pin != STATUS_LED_PIN) assert(levels.at(pin) == LOW);
    modes[pin] = mode;
}
int digitalRead(int pin) {
    assert(modes.at(pin) == INPUT || modes.at(pin) == INPUT_PULLUP);
    return rawInputs.count(pin) ? rawInputs.at(pin) : (modes.at(pin) == INPUT_PULLUP ? HIGH : LOW);
}
int analogRead(int pin) {
    assert(modes.at(pin) == INPUT);
    return rawInputs.count(pin) ? rawInputs.at(pin) : 0;
}
void analogReadResolution(uint8_t bits) { assert(bits == 12); }
void analogSetPinAttenuation(int pin, int attenuation) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    assert(pin == 1 || pin == 2 || (pin >= 4 && pin <= 10));
#else
    assert(pin == 32 || pin == 33 || pin == 34 || pin == 35 || pin == 36 || pin == 39);
#endif
    assert(attenuation == ADC_11db);
}
void digitalWrite(int pin, int value) {
    assert(modes.at(pin) == OUTPUT);  // Core 3.x requires pinMode first.
    if (pin != STATUS_LED_PIN && pin != MOTOR_STBY_PIN) {
        assert(levels.at(MOTOR_STBY_PIN) == LOW);
    }
    levels[pin] = value;
}
bool ledcAttach(uint8_t pin, uint32_t frequency, uint8_t bits) {
    assert(levels.at(MOTOR_STBY_PIN) == LOW);
    assert(pin == static_cast<uint8_t>(MOTOR_PWMA_PIN) ||
           pin == static_cast<uint8_t>(MOTOR_PWMB_PIN));
    assert(frequency == 20000 && bits == 8);
    return ++attachCalls != failAttachAt;
}
bool ledcWrite(uint8_t pin, uint32_t duty) {
    assert(levels.at(MOTOR_STBY_PIN) == LOW);  // No live direction/duty updates.
    assert(pin == static_cast<uint8_t>(MOTOR_PWMA_PIN) ||
           pin == static_cast<uint8_t>(MOTOR_PWMB_PIN));
    assert(duty <= 255);
    if (++writeCalls == failWriteAt) return false;
    duties[pin] = duty;
    return true;
}

void send(const std::string& command) {
    for (unsigned char c : command) Serial.input.push_back(c);
    // One loop is deliberately bounded; drive the remaining UART input too.
    do { loop(); } while (!Serial.input.empty());
}
void expectStopped() {
    assert(!motorIsBraking());
    assert(levels.at(MOTOR_STBY_PIN) == LOW);
    if (motorIsReady()) {
        assert(duties.at(MOTOR_PWMA_PIN) == 0);
        assert(duties.at(MOTOR_PWMB_PIN) == 0);
        assert(levels.at(MOTOR_AIN1_PIN) == LOW);
        assert(levels.at(MOTOR_AIN2_PIN) == LOW);
        assert(levels.at(MOTOR_BIN1_PIN) == LOW);
        assert(levels.at(MOTOR_BIN2_PIN) == LOW);
    }
}
void expectShortBrake() {
    assert(motorIsReady());
    assert(motorIsBraking());
    assert(levels.at(MOTOR_STBY_PIN) == HIGH);
    assert(levels.at(MOTOR_AIN1_PIN) == HIGH);
    assert(levels.at(MOTOR_AIN2_PIN) == HIGH);
    assert(levels.at(MOTOR_BIN1_PIN) == HIGH);
    assert(levels.at(MOTOR_BIN2_PIN) == HIGH);
    assert(duties.at(MOTOR_PWMA_PIN) == MOTOR_PWM_MAX);
    assert(duties.at(MOTOR_PWMB_PIN) == MOTOR_PWM_MAX);
}
void expectBrakeThenStandby(unsigned long stepMs = CONTROL_PERIOD_MS) {
    expectShortBrake();
    unsigned long elapsed = 0;
    while (elapsed + stepMs < MOTOR_SHORT_BRAKE_MS) {
        nowMs += stepMs;
        elapsed += stepMs;
        loop();
        expectShortBrake();
    }
    if (elapsed < MOTOR_SHORT_BRAKE_MS - 1) {
        nowMs += (MOTOR_SHORT_BRAKE_MS - 1) - elapsed;
        elapsed = MOTOR_SHORT_BRAKE_MS - 1;
        loop();
        expectShortBrake();
    }
    nowMs += MOTOR_SHORT_BRAKE_MS - elapsed;
    loop();
    expectStopped();
}
void expectChannel(int pwm, int in1, int in2, int speed) {
    assert(levels.at(in1) == (speed > 0 ? HIGH : LOW));
    assert(levels.at(in2) == (speed < 0 ? HIGH : LOW));
    const auto duty = static_cast<uint32_t>(speed == 0 ? 255 : std::abs(speed));
    assert(duties.at(pwm) == duty);
}
void expectSpeeds(int left, int right) {
    assert(levels.at(MOTOR_STBY_PIN) == HIGH);
    auto applyScale = [](int speed, float scale) {
        if (speed > MAX_SPEED) speed = MAX_SPEED;
        if (speed < -MAX_SPEED) speed = -MAX_SPEED;
        if (speed == 0) return 0;
        const int scaled = static_cast<int>(std::lround(static_cast<float>(speed) * scale));
        if (scaled > MAX_SPEED) return MAX_SPEED;
        if (scaled < -MAX_SPEED) return -MAX_SPEED;
        return scaled;
    };
    left = applyScale(left, LEFT_MOTOR_SPEED_SCALE);
    right = applyScale(right, RIGHT_MOTOR_SPEED_SCALE);
    if (INVERT_LEFT_MOTOR) left = -left;
    if (INVERT_RIGHT_MOTOR) right = -right;
    expectChannel(MOTOR_PWMA_PIN, MOTOR_AIN1_PIN, MOTOR_AIN2_PIN,
                  LEFT_MOTOR_IS_CHANNEL_A ? left : right);
    expectChannel(MOTOR_PWMB_PIN, MOTOR_BIN1_PIN, MOTOR_BIN2_PIN,
                  LEFT_MOTOR_IS_CHANNEL_A ? right : left);
}

void sendArmed(const std::string& command) {
    send("ARM\n");
    assert(modesStatus().armed);
    expectStopped(); // ARM never drives either channel.
    send(command);
}

#include "integration_checks.h"

int main(int argc, char** argv) {
    assert(argc == 2);
    const std::string scenario = argv[1];
    // All APIs must do nothing before initialization, even extreme inputs.
    setMotorSpeeds(INT_MIN, INT_MAX);
    motorForward(INT_MIN);
    motorShortBrake();
    motorStop();
    assert(!motorIsBraking() && levels.empty() && attachCalls == 0 && writeCalls == 0);

    if (scenario == "four-eye") {
        assert(LIVE_SENSOR_COUNT == 4);
        sensorsInit();
        assert(sensorsIsReady() && !modes.count(SENSOR_PINS[4]));
        for (unsigned mask = 0; mask < 16; ++mask) {
            for (unsigned i = 0; i < 4; ++i) rawInputs[SENSOR_PINS[i]] = (mask >> i) & 1;
            for (int broken : {LOW, HIGH, -1}) {
                rawInputs[SENSOR_PINS[4]] = broken;
                auto frame = sensorsRead(0);
                assert(frame.rawAvailable && !frame.active[4]);
                assert(frame.allActive == (mask == 15));
                assert(frame.activeCount == __builtin_popcount(mask));
                frame.active[4] = true; // Even stale filtered frames must ignore S5.
                auto line = observeLine(frame, SENSOR_INPUT_MODE, LINE_BENCH_CALIBRATION);
                assert(!line.black[4] && line.blackCount == frame.activeCount);
                if (mask == 8) assert(line.outer && line.position > 1.0f);
                if (mask == 4) assert(line.position == 0.0f);
                if (mask == 0) assert(line.reading == LineReading::Missing);
                if (mask == 15) assert(line.reading == LineReading::Ambiguous);
            }
        }
        std::cout << "PASS: S1-S4 patterns with S5 low, high or disconnected\n";
        return 0;
    }
    if (scenario == "logic") {
        runPureLogicChecks();
        tuningInit();
        runLineV5LogicChecks();
        std::cout << "PASS: logic (all 32 patterns, normalization, PID and mixing)\n";
        return 0;
    }
    if (scenario.rfind("system-", 0) == 0) {
        if (SENSOR_HARDWARE_ENABLED) setPattern("00100");
        if (MODE_BUTTON_ENABLED) rawInputs[MODE_BUTTON_PIN] = scenario == "system-held-button" ? LOW : HIGH;
        setup();
        runSystemChecks(scenario);
        std::cout << "PASS: " << scenario << '\n';
        return 0;
    }

    if (scenario == "attach-a") failAttachAt = 1;
    if (scenario == "attach-b") failAttachAt = 2;
    if (scenario == "init-write") failWriteAt = 1;
    if (scenario == "init-stop") failWriteAt = 3;
    setup();

    if (scenario == "arming") {
        runArmingChecks();
        std::cout << "PASS: arming, DISARM, SET and safe mode transitions\n";
        return 0;
    }

    if (!MOTOR_HARDWARE_ENABLED) {
        assert(!motorIsReady() && attachCalls == 0 && writeCalls == 0);
        send("MODE MOTOR_TEST\n");
        send("ARM\nLEFT 30\nRIGHT -30\nBOTH 50\nSET 30 -30\nDISARM\nSTOP\nHELP\nSTATUS\n");
        assert(!modesStatus().armed);
        assert(!modesStatus().running);
        assert(Serial.output.find("startup STOPPED and DISARMED") != std::string::npos);
        assert(Serial.output.find("HELP | STATUS | ARM") != std::string::npos);
        assert(Serial.output.find("MODE=MOTOR_TEST ARMED=0 RUN=0 MOTOR=DISABLED/FAULT") != std::string::npos);
        assert(attachCalls == 0 && writeCalls == 0); // Diagnostics never allocate motor PWM.
        send("MODE SENSOR_TEST\nMODE LINE_FOLLOW\nRUN\nSTOP\nMODE MOTOR_TEST\n");
        assert(levels.size() == 1 && levels.count(STATUS_LED_PIN));
        assert(Serial.output.find("BLOCKED") != std::string::npos);
    } else if (scenario == "attach-a" || scenario == "attach-b" ||
               scenario == "init-write" || scenario == "init-stop") {
        assert(!motorIsReady());
        expectStopped();
        send("BOTH 30\n");
        expectStopped();
        assert(Serial.output.find("MOTOR READY") == std::string::npos);
    } else {
        assert(motorIsReady());
        expectStopped();
        send("MODE MOTOR_TEST\n");
        if (scenario == "driver") {
            setMotorSpeeds(INT_MAX, INT_MIN);
            expectSpeeds(MAX_SPEED, -MAX_SPEED);
            setMotorSpeeds(0, 40);
            expectSpeeds(0, 40);
            setMotorSpeeds(-40, 0);
            expectSpeeds(-40, 0);
            motorForward(-30);
            expectSpeeds(30, 30);
            motorForward(INT_MIN);
            expectSpeeds(MAX_SPEED, MAX_SPEED);
            motorShortBrake();
            expectShortBrake();
            setMotorSpeeds(30, 30);
            expectSpeeds(30, 30);
            assert(!motorIsBraking());
            motorShortBrake();
            expectShortBrake();
            motorStop();
            expectStopped();
            setMotorSpeeds(0, 0);
            expectStopped();
            motorShortBrake();
            expectShortBrake();
            motorInit();  // Re-init stops, clears braking, and does not allocate more channels.
            expectStopped();
            assert(attachCalls == 2);
        } else if (scenario == "runtime-fault" || scenario == "stop-fault" || scenario == "brake-fault") {
            setMotorSpeeds(30, 30);
            if (scenario == "brake-fault") motorShortBrake();
            failWriteAt = writeCalls + 1;
            if (scenario == "stop-fault") motorStop();
            else if (scenario == "brake-fault") motorShortBrake();
            else setMotorSpeeds(-30, 30);
            assert(!motorIsReady());
            assert(!motorIsBraking());
            assert(levels.at(MOTOR_STBY_PIN) == LOW);
            failWriteAt = -1;
            send("BOTH 30\n");
            motorInit();
            assert(!motorIsReady());
            assert(!motorIsBraking());
            assert(levels.at(MOTOR_STBY_PIN) == LOW);
        } else {
            sendArmed("LEFT 30\r\n");
            expectSpeeds(30, 0);
            nowMs += MOTOR_TEST_TIMEOUT_MS - 1;
            loop();
            expectSpeeds(30, 0);
            ++nowMs;
            loop();
            expectBrakeThenStandby();
            sendArmed("RIGHT -40\n");
            expectSpeeds(0, -40);
            sendArmed("BOTH 50\n");
            expectSpeeds(50, 50);
            send("STOP\n");
            expectShortBrake();
            // Duplicate STOP during active Short Brake must not restart or cancel the 250 ms timer.
            nowMs += 100;
            loop();
            expectShortBrake();
            send("STOP\n");
            expectShortBrake();
            nowMs += MOTOR_SHORT_BRAKE_MS - 101;
            loop();
            expectShortBrake();
            ++nowMs;
            loop();
            expectStopped();
            // Immediate standby reasons clear an active Short Brake immediately (even without wait).
            for (const std::string immediate : {"!\n", "REVERSE 50\n", "ARM\n", "BOTH 0\n"}) {
                sendArmed("BOTH 50\n");
                expectSpeeds(50, 50);
                send("STOP\n");
                expectShortBrake();
                if (immediate == "BOTH 0\n") {
                    send(immediate);
                } else {
                    send(immediate);
                }
                expectStopped();
            }
            sendArmed("BOTH 50\n");
            send("STOP\n");
            expectShortBrake();
            send("MODE LINE_FOLLOW\n");
            expectStopped();
            send("MODE MOTOR_TEST\n");
            // Starting LEFT/RIGHT/BOTH/SET during active brake clears shortBrakeActive before motion.
            for (const std::string motion : {"LEFT 35\n", "RIGHT -35\n", "BOTH 40\n", "SET 30 -30\n"}) {
                sendArmed("BOTH 50\n");
                send("STOP\n");
                expectShortBrake();
                send(motion);
                assert(!motorIsBraking());
                assert(modesStatus().running);
                nowMs += MOTOR_SHORT_BRAKE_MS + 20;
                loop();
                assert(modesStatus().running);
                assert(!motorIsBraking());
                send("STOP\n");
                expectBrakeThenStandby();
            }
            // MOTOR_FAULT while running/braking forces immediate STBY=LOW.
            sendArmed("BOTH 50\n");
            expectSpeeds(50, 50);
            send("BOTH -50\n");
            expectSpeeds(-50, -50);
            send("!");  // No newline needed; remainder of line is discarded.
            expectStopped();
            send("BOTH 100\n");
            expectStopped();
            send("BOTH 0\n");
            expectStopped();
            const std::string overSpeed = std::to_string(MAX_SPEED + 1);
            const std::string invalid[] = {
                "LEFT\n", "BOTH " + overSpeed + "\n", "BOTH -" + overSpeed + "\n", "RIGHT 3.5\n",
                "BOTH 999999999999999999999999999999\n", "BOTH 30 junk\n",
                "left 30\n", "REVERSE 50\n", "BOTH 0x20\n", "BOTH +\n",
                "STOP extra\n", std::string(90, 'A') + "\n",
                std::string("BOTH 30\0junk\n", 13)};
            for (const auto& bad : invalid) {
                sendArmed("BOTH 30\n");
                expectSpeeds(30, 30);
                send(bad);
                expectStopped();
            }
            nowMs = ULONG_MAX - 100;
            sendArmed("BOTH 30\n");
            nowMs += MOTOR_TEST_TIMEOUT_MS;
            loop();
            expectBrakeThenStandby();  // Unsigned millis rollover.
            // Unsigned millis rollover specifically across MOTOR_SHORT_BRAKE_MS.
            nowMs = ULONG_MAX - 50;
            sendArmed("BOTH 30\n");
            send("STOP\n");
            expectBrakeThenStandby();
            const unsigned long beforeDeadline = MOTOR_TEST_TIMEOUT_MS * 4 / 5;
            const unsigned long remaining = MOTOR_TEST_TIMEOUT_MS - beforeDeadline;
            sendArmed("BOTH 30\n");
            nowMs += beforeDeadline;
            send("STATUS\nHELP\n");
            expectSpeeds(30, 30);
            nowMs += remaining;
            loop();
            expectBrakeThenStandby();  // HELP/STATUS must not extend the deadline.
            sendArmed("BOTH 30\n");
            nowMs += beforeDeadline;
            sendArmed("RIGHT 40\n");
            nowMs += remaining;
            loop();
            expectSpeeds(0, 40);  // A new valid motion starts a new pulse.
            nowMs += beforeDeadline;
            loop();
            expectBrakeThenStandby();
            assert(Serial.output.find("TIMEOUT") != std::string::npos);
        }
    }
    std::cout << "PASS: " << scenario << '\n';
}
