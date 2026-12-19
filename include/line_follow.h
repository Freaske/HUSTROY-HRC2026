#pragma once

#include "pid.h"
#include "sensors.h"
#include "tuning.h"

// M2 competition line-following constants (defined here rather than config.h).
constexpr unsigned LINE_BRANCH_FILTER_US = 45000;
constexpr unsigned LINE_BRANCH_PROBE_MAX_US = 60000;
constexpr unsigned LINE_BRANCH_IGNORE_US = 160000;
constexpr unsigned LINE_BRANCH_CORNER_WINDOW_US = 260000;
constexpr bool LINE_HEX_PREFER_RIGHT = false; // Take the left branch at the hexagon splits.
constexpr unsigned LINE_HEX_COMMIT_MAX_US = 250000;
constexpr unsigned LINE_INVERTED_BLANK_EXIT_US = 30000;
constexpr unsigned LINE_CURVE_GAP_ARM_US = 80000;
constexpr unsigned LINE_CURVE_GAP_BRIDGE_US = 110000;
constexpr unsigned LINE_CURVE_GAP_RECENT_US = 250000;
constexpr unsigned LINE_FINISH_APPROACH_LATCH_US = 3000000;
constexpr unsigned LINE_SPEED_BUMP_MAX_BARS = 4;
constexpr unsigned LINE_BUMP_BAR_MAX_US = 120000;
constexpr unsigned LINE_BUMP_BAR_PAIR_WINDOW_US = 1500000;
constexpr unsigned LINE_BUMP_FINISH_HOLD_US = 3500000;
constexpr float LINE_FINISH_BOX_TARGET_MM = 200.0f;
constexpr unsigned LINE_ALL_BLACK_T_WINDOW_US = 65000;
constexpr unsigned LINE_HEX_MODE_HOLD_US = 10000000;
constexpr float LINE_HEX_STRAIGHT_EXIT_MM = 450.0f;
constexpr unsigned LINE_HEX_ENABLE_MIN_RUN_US = 250000;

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
    unsigned clusterCount = 0;
    float leftClusterPos = 0;
    float rightClusterPos = 0;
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
    int left = 0;
    int right = 0;
};

class LineFollower {
public:
    bool onInvertedStrip() const { return invertedZoneActive_; }
    // BOOT on a visible stripe starts the same course without a blind launch.
    void enableCourseOnLine() { launchedFromBox_ = true; }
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
    void updateCourseStage(const LineObservation& line, const FollowOutput& output,
                           unsigned dtUs, const TuningParameters& settings);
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
    bool lastSharpCorner_ = false;
    bool gapBridging_ = false;
    bool hasValidHistory_ = false;
    unsigned interruptedAt_ = 0;
    unsigned ambiguityAt_ = 0;
    unsigned settledAt_ = 0;
    unsigned gapStartedAt_ = 0;
    unsigned continuousBlankUs_ = 0;
    unsigned reacquireSamples_ = 0;
    bool reacquireSkippedBlank_ = false;
    float reacquirePosition_ = 0;
    unsigned digitalEdgeAt_ = 0;
    int digitalEdgeDirection_ = 0;
    int cornerLatchDirection_ = 0;
    unsigned rightPairUs_ = 0;
    unsigned rightPairAt_ = 0;
    unsigned cornerLatchAt_ = 0;
    int pendingBranchDir_ = 0;
    unsigned pendingBranchAt_ = 0;
    unsigned pendingCenterClearUs_ = 0;
    bool pendingBranchContiguous_ = false;
    int ignoredBranchDir_ = 0;
    unsigned ignoredBranchAt_ = 0;
    bool forkApproach_ = false;
    bool branchCommitActive_ = false;
    int branchCommitSide_ = 0;
    unsigned branchCommitStartedAt_ = 0;
    bool invertedZoneActive_ = false;
    bool invertedZoneDone_ = false;
    unsigned invertedActiveUs_ = 0;
    unsigned invertedExitedAt_ = 0;
    bool hasTwoCluster_ = false;
    unsigned lastTwoClusterAt_ = 0;
    unsigned invertedBlankUs_ = 0;
    unsigned invertedBorderUs_ = 0;
    float curveError_ = 0.0f;
    unsigned curvedHoldUs_ = 0;
    bool curvedGapEligible_ = false;
    bool curvedGapActive_ = false;
    bool hasCurvedGap_ = false;
    unsigned lastCurvedGapAt_ = 0;
    unsigned straightUs_ = 0;
    unsigned runTimeUs_ = 0;
    float effectiveTravel_ = 0.0f;
    unsigned narrowLineUs_ = 0;
    unsigned blackEntryGraceUs_ = 0;
    enum class StraightProbe { None, Gap, Black };
    StraightProbe straightProbe_ = StraightProbe::None;
    float probeTravelMm_ = 0;
    unsigned probeStartedAt_ = 0;
    float dashPosition_ = 0;
    unsigned crossingUs_ = 0;
    unsigned dashCount_ = 0;
    unsigned lastDashAt_ = 0;
    bool pastDashes_ = false;
    unsigned lastBarUs_ = 0;
    bool onBar_ = false;
    unsigned bars_ = 0;
    unsigned noEdgeUs_ = 0;
    bool finishBoxProbing_ = false;
    unsigned finishBoxStartedAt_ = 0;
    float finishBoxTravelMm_ = 0.0f;
    unsigned finishMarkerUs_ = 0;
    unsigned courseStage_ = 0;
    unsigned rightArcUs_ = 0;
    unsigned topStraightUs_ = 0;
    unsigned finalTurnUs_ = 0;
    unsigned stage3TurnUs_ = 0;
    bool startLaunching_ = false;
    bool launchedFromBox_ = false;
    unsigned startLaunchUs_ = 0;
    unsigned startLaunchEdgeUs_ = 0;
    bool finishApproachArmed_ = false;
    unsigned finishApproachAt_ = 0;
    bool finishApproachLatched_ = false;
    unsigned finishApproachLatchAt_ = 0;
    unsigned speedBumpBars_ = 0;
    bool inSpeedBumpBar_ = false;
    unsigned finishBorderUs_ = 0;
    bool bumpCrossActive_ = false;
    unsigned bumpCrossStartUs_ = 0;
    unsigned bumpCount_ = 0;
    unsigned lastBumpExitUs_ = 0;
    bool bumpFinishArmed_ = false;
    unsigned bumpFinishArmedAt_ = 0;
    bool sawAllBlack_ = false;
    unsigned allBlackAt_ = 0;
    bool wallEntry_ = false;
    bool extendHexExit_ = false;
    unsigned lastHexOuter_ = 0;
    unsigned hexTurnUs_ = 0;
    bool hexModeActive_ = false;
    unsigned hexModeAt_ = 0;
    unsigned hexYCount_ = 0;
    unsigned lastHexYAt_ = 0;
    unsigned hexLeftCornerCount_ = 0;
    unsigned lastHexLeftCornerAt_ = 0;
    bool hexLeftCornerLatched_ = false;
    float hexSinceY2Mm_ = 0.0f;
    float hexApexMm_ = 0.0f;
    unsigned hexLeftHoldUs_ = 0;
    unsigned hexExitPhase_ = 0;
    unsigned hexExitStartUs_ = 0;
    bool hexExitSawLeft_ = false;
    bool hexExitSawBlankOrEdge_ = false;
    bool hexExitReversing_ = false;
    float hexSinceLastYMm_ = 0.0f;
    unsigned hexExitEdgeConfirmUs_ = 0;
    unsigned hexYTurnElapsedUs_ = 0;
    float hexStraightMm_ = 0.0f;
    bool hexExitTaken_ = false;
    int direction_ = 0;
    int directionCandidate_ = 0;
    std::array<int, 2> motorSigns_{};
    std::array<unsigned, 2> motorStartedAt_{};
};
