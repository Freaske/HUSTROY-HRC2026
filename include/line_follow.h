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
    bool sharpCorner = false;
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
    bool bumpActive = false;
    bool gearActive = false;
    int left = 0;
    int right = 0;
};

class LineFollower {
public:
    void enableStartLaunch() { startLaunching_ = true; launchedFromBox_ = true; startLaunchUs_ = 0; }
    FollowOutput update(const LineObservation& line, const TuningParameters& settings,
                        unsigned nowUs, unsigned dtUs);

private:
    FollowOutput control(const LineObservation& line, const TuningParameters& settings,
                         unsigned nowUs, unsigned dtUs);
    unsigned routeSegment_ = 0;
    float routeOffsetMm_ = 0;
    float routeSpeedMmS_ = 0;
    float routeTurnMmS_ = 0;
    unsigned mapBlindUs_ = 0;
    unsigned mapValidSamples_ = 0;
    int wheelDuty(float request, unsigned wheel, unsigned nowUs, const TuningParameters& settings);
    void recordTravel(const FollowOutput& output, float dt, const TuningParameters& settings);
    void updateCourseStage(const LineObservation& line, const FollowOutput& output, unsigned dtUs);
    FollowOutput drive(FollowOutput output, float steering, int reverseLimit,
                      unsigned nowUs, const TuningParameters& settings);

    PidController pid_{{0, 0, 0, 1, 1}};
    float lastError_ = 0;
    float derivative_ = 0;
    float base_ = 0;
    float curveLevel_ = 0;
    bool derivativeReady_ = false;
    bool interrupted_ = false;
    bool settling_ = false;
    bool ambiguity_ = false;
    bool reverseAtEdge_ = false;
    bool lastOuter_ = false;
    bool gapBridging_ = false;
    bool hasValidHistory_ = false;
    unsigned interruptedAt_ = 0;
    unsigned ambiguityAt_ = 0;
    unsigned settledAt_ = 0;
    unsigned gapStartedAt_ = 0;
    unsigned reacquireSamples_ = 0;
    bool reacquireSkippedBlank_ = false;
    float reacquirePosition_ = 0;
    unsigned digitalEdgeAt_ = 0;
    int digitalEdgeDirection_ = 0;
    int cornerLatchDirection_ = 0;
    unsigned cornerLatchAt_ = 0;
    int pendingBranchDir_ = 0;
    unsigned pendingBranchAt_ = 0;
    unsigned straightUs_ = 0;
    unsigned runTimeUs_ = 0;
    float effectiveTravel_ = 0.0f;
    unsigned noEdgeUs_ = 0;
    bool finishBoxProbing_ = false;
    unsigned finishBoxStartedAt_ = 0;
    unsigned finishMarkerUs_ = 0;
    unsigned courseStage_ = 0;
    unsigned rightArcUs_ = 0;
    unsigned topStraightUs_ = 0;
    unsigned finalTurnUs_ = 0;
    bool startLaunching_ = false;
    bool launchedFromBox_ = false;
    unsigned startLaunchUs_ = 0;
    bool finishApproachArmed_ = false;
    unsigned finishApproachAt_ = 0;
    unsigned finishBorderUs_ = 0;
    unsigned bumpSlowUs_ = 0;
    unsigned bumpCrossUs_ = 0;
    unsigned bumpGraceUs_ = 0;
    unsigned bumpCount_ = 0;
    unsigned bumpClearUs_ = 0;
    bool inBumpPulse_ = false;
    unsigned gearModeUs_ = 0;
    unsigned gearStraightUs_ = 0;
    int lastTurnDir_ = 0;
    unsigned lastTurnAt_ = 0;
    unsigned gearFlipCount_ = 0;
    int direction_ = 0;
    int directionCandidate_ = 0;
    std::array<int, 2> motorSigns_{};
    std::array<unsigned, 2> motorStartedAt_{};
};
