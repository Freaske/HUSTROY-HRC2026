#pragma once

#include "pid.h"
#include "sensors.h"
#include "tuning.h"

struct LineCalibration {
    std::array<int, SENSOR_COUNT> white;
    std::array<int, SENSOR_COUNT> black;
    std::array<int, SENSOR_COUNT> floor; // Background bound in the direction of black.
    std::array<float, SENSOR_COUNT> coordinates;

    int blackThreshold(std::size_t eye) const;
};

// V5 USB-only white and lateral tape captures. See docs/line-follow-v5.vi.md.
// A live or saved CAL can override this measured profile.
constexpr LineCalibration LINE_BENCH_CALIBRATION{
    {{240, 227, 206, 197, 1186}}, {{3851, 4095, 3671, 3579, 4095}},
    {{360, 310, 320, 315, 2190}}, {{-2, -1, 0, 1, 2}}};

<<<<<<< Updated upstream
constexpr unsigned LINE_PERIOD_US = 10000;
constexpr unsigned LINE_STALE_US = 50000;
constexpr unsigned LINE_BLIND_BRIDGE_US = 20000;
constexpr unsigned LINE_LOSS_LIMIT_US = 300000;
constexpr unsigned LINE_AMBIGUITY_LIMIT_US = 80000;
constexpr unsigned LINE_SETTLE_US = 140000;
constexpr unsigned LINE_PRIMARY_SEARCH_US = 110000;
constexpr unsigned LINE_REACQUIRE_SAMPLES = 3;
// N20 gear motors on 4xAA: 74 duty on one wheel could not pivot the robot on the floor (27/11),
// so the pivot and inner-wheel reverse limits must sit above the motor dead band.
constexpr int LINE_SEARCH_PWM_LIMIT = 85;
constexpr int LINE_REVERSE_PWM_LIMIT = 80;
constexpr float LINE_DERIVATIVE_TAU_S = 0.045f;
constexpr float LINE_MIN_PEAK = 0.14f;
constexpr float LINE_MIN_MASS = 0.21f;

=======
>>>>>>> Stashed changes
const LineCalibration& lineCalibration();
bool lineCalibrationApplied();
unsigned lineCalibrationRevision();
bool lineCalibrationValid(const LineCalibration& calibration);

enum class LineReading { Invalid, Missing, Position, Ambiguous };
struct LineObservation {
    std::array<float, SENSOR_COUNT> strength{};
    std::array<bool, SENSOR_COUNT> black{};
    unsigned blackCount = 0;
    LineReading reading = LineReading::Invalid;
    float position = 0;
    float confidence = 0;
    bool signal = false; // Qualified reflectance, including ambiguous clusters.
    bool outer = false;
};

LineObservation observeLine(const SensorFrame& frame, SensorInputMode mode,
                            const LineCalibration& calibration);

enum class FollowState { Tracking, Search, Recover, Ambiguous };
const char* followStateName(FollowState state);

struct FollowOutput {
    FollowState state = FollowState::Tracking;
    const char* fault = nullptr;
    float error = 0;
    float p = 0;
    float i = 0;
    float d = 0;
    float base = 0;
    float correction = 0;
    int left = 0;
    int right = 0;
};

class LineFollower {
public:
    FollowOutput update(const LineObservation& line, const TuningParameters& settings,
                        unsigned nowUs, unsigned dtUs);

private:
    int wheelDuty(float request, unsigned wheel, unsigned nowUs, const TuningParameters& settings);
    FollowOutput drive(FollowOutput output, float steering, int reverseLimit,
                      unsigned nowUs, const TuningParameters& settings);

    PidController pid_{{0, 0, 0, 1, 1}};
    float lastError_ = 0;
    float derivative_ = 0;
    float base_ = 0;
    bool derivativeReady_ = false;
    bool interrupted_ = false;
    bool settling_ = false;
    bool ambiguity_ = false;
    bool reverseAtEdge_ = false;
    unsigned interruptedAt_ = 0;
    unsigned ambiguityAt_ = 0;
    unsigned settledAt_ = 0;
    unsigned reacquireSamples_ = 0;
    int direction_ = 0;
    int directionCandidate_ = 0;
    std::array<int, 2> motorSigns_{};
    std::array<unsigned, 2> motorStartedAt_{};
};
