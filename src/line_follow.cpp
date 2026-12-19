#include "line_follow.h"
#include "config.h"
#include "hrc_course.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr float DIGITAL_SHARP_EDGE_POSITION = 1.4f; // Includes the outer two eyes together.
constexpr float DIGITAL_REACQUIRE_MAX_STEP = 2.0f; // Sensor pitches between consecutive candidates.
struct DigitalCornerRule {
    std::array<bool, SENSOR_COUNT> pattern;
    std::size_t edgeIndex;
    float scale;
    float confidence;
};
constexpr DigitalCornerRule DIGITAL_CORNER_RULES[] = {
    {{{true, true, true, true, false}}, 0, 1.0f, 1.0f},
    {{{false, true, true, true, true}}, SENSOR_COUNT - 1, 1.0f, 1.0f},
    {{{true, true, true, false, false}}, 0, 0.90f, 1.0f},
    {{{false, false, true, true, true}}, SENSOR_COUNT - 1, 0.90f, 1.0f},
    {{{true, false, true, false, false}}, 0, 0.925f, 0.95f},
    {{{false, false, true, false, true}}, SENSOR_COUNT - 1, 0.925f, 0.95f},
    {{{true, false, true, true, false}}, 0, 0.925f, 0.95f},
    {{{false, true, true, false, true}}, SENSOR_COUNT - 1, 0.925f, 0.95f},
    {{{true, false, false, true, false}}, 0, 0.95f, 0.90f},
    {{{false, true, false, false, true}}, SENSOR_COUNT - 1, 0.95f, 0.90f},
};
float unit(float value) { return std::clamp(value, 0.0f, 1.0f); }
int sign(float value) { return (value > 0) - (value < 0); }
float wheelCeiling(const TuningParameters& settings) {
    return std::min(MAX_SPEED, settings.speed + LINE_STEERING_HEADROOM_PWM);
}
float steeringLimit(float ceiling, int reverse) {
    return std::min(ceiling, (ceiling + reverse) * 0.5f);
}
float shapeDigitalError(float error) {
    const float magnitude = std::abs(error);
    return error * (1.0f + 0.60f * std::max(0.0f, magnitude - 1.0f));
}
bool isInvertedWhiteLinePattern(const std::array<bool, SENSOR_COUNT>& black) {
    unsigned whiteCount = 0;
    unsigned firstWhite = SENSOR_COUNT;
    unsigned lastWhite = 0;
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
        if (!black[i]) {
            ++whiteCount;
            if (firstWhite == SENSOR_COUNT) firstWhite = static_cast<unsigned>(i);
            lastWhite = static_cast<unsigned>(i);
        }
    }
    return whiteCount >= 1 && whiteCount <= 3 && lastWhite - firstWhite + 1 == whiteCount;
}
int classifyBranchTrigger(const LineObservation& line, bool& contiguous) {
    const auto& b = line.black;
    if constexpr (SENSOR5_DISABLED_4EYE_HOTFIX) {
        if (line.sharpCorner && b[1] && b[2] && b[3] && !b[0]) {
            contiguous = true;
            return 1;
        }
    }
    if (line.sharpCorner && b[2] && b[3] && b[4] && !b[0]) {
        contiguous = true;
        return 1;
    }
    if (line.sharpCorner && b[0] && b[1] && b[2] && !b[4]) {
        contiguous = true;
        return -1;
    }
    if (b[4] && !b[0] && ((b[1] && !b[2]) || ((b[1] || b[2]) && !b[3]))) {
        contiguous = false;
        return 1;
    }
    if (b[0] && !b[4] && ((b[3] && !b[2]) || ((b[3] || b[2]) && !b[1]))) {
        contiguous = false;
        return -1;
    }
    contiguous = false;
    return 0;
}
LineObservation stripIgnoredOuterEye(const LineObservation& line, int ignoredDir) {
    SensorFrame masked{};
    masked.rawAvailable = true;
    masked.active = line.black;
    masked.active[ignoredDir < 0 ? 0 : SENSOR_COUNT - 1] = false;
    return observeLine(masked, SensorInputMode::DIGITAL_DO, LINE_BENCH_CALIBRATION);
}
}

int LineCalibration::blackThreshold(std::size_t eye) const {
    const int span = black[eye] - white[eye];
    // Round toward black so the integer threshold matches the halfway rule.
    return white[eye] + (span + sign(span)) / 2;
}

bool lineCalibrationValid(const LineCalibration& cal) {
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
        const int white = cal.white[i], black = cal.black[i], floor = cal.floor[i];
        if (white < 0 || white > SENSOR_ADC_MAX || black < 0 || black > SENSOR_ADC_MAX ||
            floor < 0 || floor > SENSOR_ADC_MAX || !std::isfinite(cal.coordinates[i]) ||
            std::abs(cal.coordinates[i]) > 4.0f ||
            (i > 0 && cal.coordinates[i] <= cal.coordinates[i - 1])) return false;
        const int delta = black - white;
        const int span = std::abs(delta);
        const int polarity = delta < 0 ? -1 : 1;
        const int background = polarity * (floor - white);
        if (span < LINE_MIN_CONTRAST_ADC || background < 0 || background >= span / 2) return false;
    }
    return cal.coordinates.front() < 0 && cal.coordinates.back() > 0;
}

LineObservation observeLine(const SensorFrame& frame, SensorInputMode mode,
                            const LineCalibration& cal) {
    LineObservation line;
    if (!frame.rawAvailable) return line;
    std::array<float, SENSOR_COUNT> weights{};
    int strong = 0;
    for (std::size_t i = 0; i < LIVE_SENSOR_COUNT; ++i) {
        if (mode == SensorInputMode::DIGITAL_DO) {
            weights[i] = line.strength[i] = frame.active[i] ? 1.0f : 0.0f;
            line.black[i] = frame.active[i];
        } else {
            const float span = static_cast<float>(cal.black[i] - cal.white[i]);
            if (span == 0) return {};
            const float floor = (cal.floor[i] - cal.white[i]) / span;
            line.strength[i] = unit((frame.raw[i] - cal.white[i]) / span);
            weights[i] = unit((line.strength[i] - floor) / (1.0f - floor));
            const int threshold = cal.blackThreshold(i);
            line.black[i] = span > 0 ? frame.raw[i] >= threshold : frame.raw[i] <= threshold;
        }
        if (line.black[i]) ++line.blackCount;
        if (weights[i] >= 0.55f) ++strong;
    }

    unsigned clusters = 0;
    float lastClusterPos = 0.0f;
    float maxClusterConf = 0.0f;
    bool clusterOuter = false;
    for (std::size_t first = 0; first < SENSOR_COUNT;) {
        if (weights[first] <= 0.025f) { ++first; continue; }
        float total = 0, moment = 0, peak = 0;
        std::size_t end = first;
        while (end < SENSOR_COUNT && weights[end] > 0.025f) {
            total += weights[end];
            moment += weights[end] * cal.coordinates[end];
            peak = std::max(peak, weights[end]);
            ++end;
        }
        if (peak >= LINE_MIN_PEAK && total >= LINE_MIN_MASS) {
            ++clusters;
            const float pos = moment / total;
            if (clusters == 1) line.leftClusterPos = pos;
            line.rightClusterPos = pos;
            lastClusterPos = pos;
            maxClusterConf = std::max(maxClusterConf, unit(0.75f * peak + 0.25f * total));
            clusterOuter = clusterOuter || (first == 0 && weights.front() >= LINE_MIN_MASS) ||
                           (end == SENSOR_COUNT && weights.back() >= LINE_MIN_MASS);
        }
        first = end;
    }
    line.clusterCount = clusters;
    if (mode == SensorInputMode::DIGITAL_DO) {
        if constexpr (SENSOR5_DISABLED_4EYE_HOTFIX) {
            const auto& b = line.black;
            if (b[0] && b[1] && b[2] && b[3]) {
                line.reading = LineReading::Ambiguous;
                line.position = 0.0f;
                line.confidence = 1.0f;
                line.signal = true;
                line.outer = true;
                line.sharpCorner = false;
                return line;
            }
        }
        for (const auto& rule : DIGITAL_CORNER_RULES) {
            if (line.black == rule.pattern) {
                line.reading = LineReading::Position;
                line.position = cal.coordinates[rule.edgeIndex] * rule.scale;
                line.confidence = rule.confidence;
                line.signal = true;
                line.outer = true;
                line.sharpCorner = true;
                return line;
            }
        }
        if constexpr (SENSOR5_DISABLED_4EYE_HOTFIX) {
            const auto& b = line.black;
            if (!b[0] && !b[1] && !b[2] && b[3] && !b[4]) {
                line.reading = LineReading::Position;
                line.position = 1.85f;
                line.confidence = 0.95f;
                line.signal = true;
                line.outer = true;
                line.sharpCorner = false;
                return line;
            }
            if (!b[0] && b[1] && b[2] && b[3] && !b[4]) {
                line.reading = LineReading::Position;
                line.position = 1.75f;
                line.confidence = 0.95f;
                line.signal = true;
                line.outer = true;
                line.sharpCorner = true;
                return line;
            }
        }
    }
    line.position = lastClusterPos;
    line.confidence = maxClusterConf;
    line.outer = clusterOuter;
    line.signal = clusters != 0;
    if (clusters > 1 || strong >= 4 || line.blackCount == SENSOR_COUNT ||
        (weights.front() >= LINE_MIN_MASS && weights.back() >= LINE_MIN_MASS)) {
        line.reading = LineReading::Ambiguous;
        line.position = 0;
        line.signal = true;
    } else {
        line.reading = clusters == 1 ? LineReading::Position : LineReading::Missing;
    }
    return line;
}

const char* followStateName(FollowState state) {
    switch (state) {
        case FollowState::Search: return "SEARCH";
        case FollowState::Recover: return "RECOVER";
        case FollowState::Ambiguous: return "AMBIGUOUS";
        default: return "TRACKING";
    }
}

int LineFollower::wheelDuty(float request, unsigned wheel, unsigned nowUs,
                            const TuningParameters& settings) {
    // Hysteresis avoids cycling through zero or reversing on every small correction.
    const int direction = sign(request);
    const float threshold = direction == motorSigns_[wheel] ? 2.0f : 5.0f;
    if (std::abs(request) < threshold) {
        motorSigns_[wheel] = 0;
        return 0;
    }
    if (direction != motorSigns_[wheel]) {
        // A commanded sign reversal gets one neutral control tick.
        const bool reversing = motorSigns_[wheel] != 0;
        motorSigns_[wheel] = reversing ? 0 : direction;
        motorStartedAt_[wheel] = nowUs;
        if (reversing) return 0;
    }
    const unsigned index = 2 * wheel + (direction < 0 ? 1 : 0);
    const int floor = nowUs - motorStartedAt_[wheel] < 60000 ? settings.start[index]
                                                           : settings.sustain[index];
    return direction * std::max(static_cast<int>(std::lround(std::abs(request))), floor);
}

void LineFollower::recordTravel(const FollowOutput& output, float dt,
                                const TuningParameters& settings) {
    if (output.fault || output.state == FollowState::Search || output.state == FollowState::Ambiguous) return;
    const float effL = output.left > 0
                           ? std::max(0.0f, static_cast<float>(output.left) - 0.75f * settings.sustain[0])
                           : 0.0f;
    const float effR = output.right > 0
                           ? std::max(0.0f, static_cast<float>(output.right) - 0.75f * settings.sustain[2])
                           : 0.0f;
    effectiveTravel_ += 0.5f * (effL + effR) * dt;
}

void LineFollower::updateCourseStage(const LineObservation& line, const FollowOutput& output,
                                     unsigned dtUs, const TuningParameters& settings) {
    if (output.fault || finishBoxProbing_) return;
    // A slow opening hairpin can outlast the time gate for the final arc.
    if (launchedFromBox_ && !invertedZoneDone_ && !hexExitTaken_ && !pastDashes_) return;
    if (hexModeActive_) {
        courseStage_ = 0;
        rightArcUs_ = 0;
        topStraightUs_ = 0;
        finalTurnUs_ = 0;
        finishApproachArmed_ = false;
        finishApproachLatched_ = false;
        speedBumpBars_ = 0;
        bumpCrossActive_ = false;
        bumpCount_ = 0;
        bumpFinishArmed_ = false;
        return;
    }
    const int turnDiffThreshold = std::min(110, std::max(55, (settings.speed * 70) / 100));
    if (courseStage_ == 0) {
        if (runTimeUs_ < 4000000u || effectiveTravel_ < 180.0f) return;
        if (line.reading == LineReading::Position && output.state != FollowState::Search) {
            if (output.error > 0.25f) {
                rightArcUs_ = std::min(rightArcUs_ + dtUs, 3000000u);
            } else if (output.error < -0.25f) {
                const unsigned decay = (3 * dtUs) / 2;
                rightArcUs_ = rightArcUs_ > decay ? rightArcUs_ - decay : 0;
            } else {
                const unsigned decay = dtUs / 10;
                rightArcUs_ = rightArcUs_ > decay ? rightArcUs_ - decay : 0;
            }
            if (rightArcUs_ >= LINE_FINISH_R500_ARC_US) {
                courseStage_ = 1;
                topStraightUs_ = 0;
            }
        }
        return;
    }
    if (courseStage_ == 1) {
        if (line.reading == LineReading::Position && output.state != FollowState::Search) {
            if (output.error <= 0.25f) {
                topStraightUs_ = std::min(topStraightUs_ + dtUs, 3000000u);
            } else {
                const unsigned decay = 2 * dtUs;
                topStraightUs_ = topStraightUs_ > decay ? topStraightUs_ - decay : 0;
            }
            if (topStraightUs_ >= LINE_FINISH_TOP_STRAIGHT_US) {
                courseStage_ = 2;
                finalTurnUs_ = 0;
            }
        }
        return;
    }
    if (courseStage_ == 2) {
        const int diff = output.left - output.right;
        const bool rightFinalTurn = output.right <= 0 && diff >= turnDiffThreshold;
        const bool leftFinalTurn = launchedFromBox_ && runTimeUs_ >= LINE_FINISH_BOX_MIN_RUN_US &&
                                   effectiveTravel_ >= 500.0f &&
                                   output.left <= LINE_LEFT_INNER_PWM && diff <= -turnDiffThreshold;
        if (rightFinalTurn || leftFinalTurn) {
            finalTurnUs_ = std::min(finalTurnUs_ + dtUs, 1000000u);
        } else if (!launchedFromBox_ ? (diff <= -40) : (std::abs(diff) <= 40)) {
            finalTurnUs_ = 0;
        }
        if (finalTurnUs_ >= LINE_FINISH_FINAL_TURN_US) {
            courseStage_ = 3;
            // The observed final turn anchors the last straight independently
            // of wheel slip accumulated since START.
            if (launchedFromBox_) {
                routeSegment_ = hrc::segmentCount - 1;
                routeOffsetMm_ = 0;
            }
            noEdgeUs_ = 0;
            stage3TurnUs_ = 0;
        }
        return;
    }
    if (courseStage_ == 3) {
        if (launchedFromBox_ && speedBumpBars_ == 0 && !bumpFinishArmed_ && !finishBoxProbing_) {
            const int diff = output.left - output.right;
            if (std::abs(diff) >= turnDiffThreshold) {
                stage3TurnUs_ = std::min(stage3TurnUs_ + dtUs, 1000000u);
                if (stage3TurnUs_ >= 45000u) {
                    finishApproachArmed_ = false;
                    finishApproachLatched_ = false;
                    noEdgeUs_ = 0;
                }
            } else {
                stage3TurnUs_ = 0;
            }
        } else {
            stage3TurnUs_ = 0;
        }
    }
}

FollowOutput LineFollower::drive(FollowOutput output, float steering, int reverseLimit,
                                 unsigned nowUs, const TuningParameters& settings) {
    // The dashed arc bends right. Limit steering so a radial STOP spoke
    // cannot request reverse. Search and recovery keep their normal limits.
    if (dashCount_ >= 2 && nowUs - lastDashAt_ < 320000u &&
        output.state != FollowState::Search && output.state != FollowState::Ambiguous) {
        output.base = std::min(settings.speed, 115);
        steering = gapBridging_
                       ? 14
                       : std::clamp(static_cast<int>(dashPosition_ * 18) + 11, -36, 24);
        reverseLimit = 0;
    }
    // Lower common forward demand first as steering uses the available positive headroom.
    const float ceiling = wheelCeiling(settings);
    const int maxCeilingPwm = std::min(MAX_SPEED, static_cast<int>(std::lround(ceiling)));
    const float bound = steeringLimit(ceiling, reverseLimit);
    output.correction = std::clamp(steering, -bound, bound);
    const float turn = std::abs(output.correction);
    output.base = std::clamp(output.base, std::max(0.0f, turn - reverseLimit), ceiling - turn);
    float leftReq = output.base + output.correction;
    float rightReq = output.base - output.correction;
    const bool hasDeadBand = settings.sustain[0] > 0 || settings.sustain[2] > 0 ||
                             settings.start[0] > 0 || settings.start[2] > 0;

    if (output.correction < -0.5f) {
        const bool brakeLeft = leftReq <= LINE_LEFT_INNER_PWM ||
                               (hasDeadBand && turn >= 36.0f && leftReq < settings.sustain[0] * 0.72f);
        if (brakeLeft) {
            if (hasDeadBand && turn >= 36.0f) {
                rightReq = std::min(ceiling, std::max(rightReq, static_cast<float>(settings.start[2]) + 30.0f + turn * 1.10f));
            }
            output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), -reverseLimit, MAX_SPEED);
            // Signal a tight left turn to the course mixer
            // and bypass the startup floor so it does not widen the turn.
            motorSigns_[0] = 0;
            output.left = output.right > LINE_LEFT_INNER_PWM ? LINE_LEFT_INNER_PWM : 0;
            return output;
        }
        output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), -reverseLimit, MAX_SPEED);
        output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), 0, MAX_SPEED);
        if (output.right <= 0) {
            // The right wheel has its own neutral tick when leaving reverse.
            // Keep forward drive on the loaded left wheel when back on center.
            if (std::abs(output.error) > 0.6f || output.base <= 0) {
                output.left = 0;
                motorSigns_[0] = 0;
            }
        } else if (hasDeadBand && output.left > 0) {
            const float desiredDiff = std::max(2.0f, rightReq - leftReq);
            const int desiredOutside = output.left + static_cast<int>(std::lround(desiredDiff));
            output.right = std::min(maxCeilingPwm, std::max(output.right, desiredOutside));
            if (output.left >= output.right - static_cast<int>(std::lround(desiredDiff * 0.35f))) {
                const int capped = std::max(0, output.right - static_cast<int>(std::lround(desiredDiff * 0.5f)));
                if (capped < settings.sustain[0]) {
                    motorSigns_[0] = 0;
                    output.left = output.right > LINE_LEFT_INNER_PWM ? LINE_LEFT_INNER_PWM : 0;
                } else {
                    output.left = capped;
                }
            }
        }
        return output;
    }

    if (output.correction > 0.5f) {
        const bool cutRight = rightReq <= 0.0f ||
                              (hasDeadBand && turn >= 36.0f && rightReq < settings.sustain[2] * 0.72f);
        if (cutRight) {
            if (hasDeadBand && turn >= 36.0f) {
                leftReq = std::min(ceiling, std::max(leftReq, static_cast<float>(settings.sustain[0]) + turn * 0.95f));
            }
            output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), 0, MAX_SPEED);
            if (reverseLimit > 0 && rightReq < -4.0f) {
                output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), -reverseLimit, MAX_SPEED);
            } else {
                motorSigns_[1] = 0;
                output.right = 0;
            }
            return output;
        }
        output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), 0, MAX_SPEED);
        output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), -reverseLimit, MAX_SPEED);
        if (output.left <= 0) {
            output.right = 0;
            motorSigns_[1] = 0;
        } else if (hasDeadBand && output.right > 0) {
            const float desiredDiff = std::max(2.0f, leftReq - rightReq);
            const int desiredOutside = output.right + static_cast<int>(std::lround(desiredDiff));
            output.left = std::min(maxCeilingPwm, std::max(output.left, desiredOutside));
            if (output.right >= output.left - static_cast<int>(std::lround(desiredDiff * 0.35f))) {
                const int capped = std::max(0, output.left - static_cast<int>(std::lround(desiredDiff * 0.5f)));
                if (capped < settings.sustain[2]) {
                    motorSigns_[1] = 0;
                    output.right = 0;
                } else {
                    output.right = capped;
                }
            }
        }
        return output;
    }

    output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), -reverseLimit, MAX_SPEED);
    output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), 0, MAX_SPEED);
    return output;
}

FollowOutput LineFollower::update(const LineObservation& line, const TuningParameters& settings,
                                  unsigned nowUs, unsigned dtUs) {
    // Integrate the command that was active during the elapsed tick. Express a
    // point turn in equivalent wheel travel so its zero-length vertex is traversable.
    if (launchedFromBox_ && !startLaunching_ && dtUs < LINE_STALE_US &&
        routeSegment_ < hrc::segmentCount) {
        float remaining = dtUs * 1e-6f;
        while (remaining > 0 && routeSegment_ < hrc::segmentCount) {
            const auto& segment = hrc::route[routeSegment_];
            const bool pivot = segment.lengthMm == 0;
            const float speed = pivot ? sign(segment.turnRad) * routeTurnMmS_ : routeSpeedMmS_;
            if (speed <= 0) break;
            const float length = pivot ? std::abs(segment.turnRad) * hrc::wheelTrackMm / 2
                                       : segment.lengthMm;
            const float timeToEnd = (length - routeOffsetMm_) / speed;
            if (remaining < timeToEnd) {
                routeOffsetMm_ += speed * remaining;
                break;
            }
            remaining -= timeToEnd;
            routeOffsetMm_ = 0;
            ++routeSegment_;
        }
    }
    // Repeated short blanks identify the dashed arc. Count each gap once.
    if (launchedFromBox_ && runTimeUs_ > 6000000u && !hexModeActive_ && hexExitPhase_ == 0 &&
        (!hexExitTaken_ || nowUs - hexExitStartUs_ > 1500000u) && !pastDashes_) {
        const unsigned dashResetUs = dashCount_ >= 10 ? 220000u : 360000u;
        if (dashCount_ && nowUs - lastDashAt_ > dashResetUs) {
            pastDashes_ = dashCount_ >= 5;
            dashCount_ = 0;
        }
        if (line.reading == LineReading::Missing && !interrupted_ && !gapBridging_ &&
            (!dashCount_ || nowUs - lastDashAt_ > 45000u)) {
            ++dashCount_;
            lastDashAt_ = nowUs;
        }
    }
    dashPosition_ = INVERT_PID_ERROR ? -line.position : line.position;
    const auto out = control(line, settings, nowUs, dtUs);
    routeSpeedMmS_ = (out.left + out.right) * 0.5f * hrc::mmPerSecondPerPwm;
    routeTurnMmS_ = (out.left - out.right) * 0.5f * hrc::mmPerSecondPerPwm;
    return out;
}

FollowOutput LineFollower::control(const LineObservation& rawLine, const TuningParameters& settings,
                                   unsigned nowUs, unsigned dtUs) {
    FollowOutput output;
    constexpr unsigned ALL_BLACK_COUNT = LIVE_SENSOR_COUNT;
    if (rawLine.reading == LineReading::Invalid) { output.fault = "SENSOR_FAULT"; return output; }
    if (dtUs == 0 || dtUs >= LINE_STALE_US) { output.fault = "STALE_CONTROL"; return output; }
    const bool digital = SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO;
    const float dt = dtUs * 0.000001f;
    if (startLaunching_) {
        // Allow the slower drivetrain to clear START before sweeping.
        constexpr unsigned sweepAtUs = LINE_START_LAUNCH_LIMIT_US * 7 / 10;
        bool exitLaunch = false;
        if (rawLine.reading == LineReading::Position && !rawLine.sharpCorner && rawLine.blackCount <= 2) {
            if (!rawLine.outer && startLaunchUs_ < sweepAtUs) {
                startLaunchEdgeUs_ = 0;
                exitLaunch = true;
            } else {
                startLaunchEdgeUs_ += dtUs;
                const unsigned edgeHoldUs = startLaunchUs_ >= sweepAtUs ? 20000u : 15000u;
                if (startLaunchEdgeUs_ >= edgeHoldUs) {
                    startLaunchEdgeUs_ = 0;
                    exitLaunch = true;
                }
            }
        } else {
            startLaunchEdgeUs_ = 0;
        }
        if (exitLaunch) {
            startLaunching_ = false;
            routeOffsetMm_ = -hrc::sensorAheadMm;
            pid_.reset();
            derivativeReady_ = false;
            straightUs_ = 0;
        } else {
            startLaunchUs_ += dtUs;
            if (startLaunchUs_ >= LINE_START_LAUNCH_LIMIT_US) {
                base_ = 0;
                motorSigns_ = {};
                output.state = FollowState::Search;
                output.fault = "START_LINE_NOT_FOUND";
                return output;
            }
            output.state = FollowState::Tracking;
            output.error = 0.0f;
            const float target = std::min(static_cast<float>(settings.speed), static_cast<float>(LINE_START_LAUNCH_PWM));
            const float maxRise = (base_ < 1.0f) ? 900.0f * dt : 1200.0f * dt;
            base_ = std::clamp(target, std::max(0.0f, base_ - 3000.0f * dt), base_ + maxRise);
            output.base = base_;
            // If the outgoing stripe is outside the array, sweep right
            // then left within the existing one-second launch deadline.
            if (startLaunchUs_ >= sweepAtUs) {
                const bool right = startLaunchUs_ < sweepAtUs + 90000u;
                if (!right) motorSigns_[0] = 0;
                output.left = right ? wheelDuty(std::min(100, settings.speed), 0, nowUs, settings) : LINE_LEFT_INNER_PWM;
                output.right = wheelDuty(right ? -std::min(90, settings.speed) : std::min(125, settings.speed), 1, nowUs, settings);
                output.base = base_ = 0;
                return output;
            }
            const float bound = steeringLimit(wheelCeiling(settings), 0);
            pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
            const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, 0.0f);
            if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
            output.p = pid.p;
            output.i = pid.i;
            output.d = pid.d;
            return drive(output, pid.output, 0, nowUs, settings);
        }
    }
    const auto driveFinishStraight = [&](FollowOutput result, bool decel, bool useLaunchSpeed = false) -> FollowOutput {
        result.state = FollowState::Tracking;
        result.error = 0.0f;
        if (decel) {
            base_ = std::max(0.0f, base_ - 2200.0f * dt);
        } else {
            const float target = useLaunchSpeed
                ? std::min(static_cast<float>(settings.speed), static_cast<float>(LINE_START_LAUNCH_PWM))
                : (settings.speed > 0
                       ? std::min(std::max(settings.speed * 0.80f, 90.0f),
                                  static_cast<float>(LINE_FINISH_BOX_PARK_PWM))
                       : 0.0f);
            base_ = std::clamp(target, std::max(0.0f, base_ - 3000.0f * dt), base_ + 1100.0f * dt);
        }
        result.base = base_;
        if (decel && base_ < 10.0f) {
            motorSigns_ = {};
            return result;
        }
        const float parkTrim = base_ < 20.0f ? 0.0f :
                               std::clamp(static_cast<float>(settings.trim), -base_ * 0.25f, base_ * 0.25f);
        const float bound = steeringLimit(wheelCeiling(settings), 0);
        pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
        const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, parkTrim);
        if (!pid.valid) { result.fault = "PID_INVALID"; return result; }
        result.p = pid.p;
        result.i = pid.i;
        result.d = pid.d;
        return drive(result, pid.output, 0, nowUs, settings);
    };
    if (cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ > 260000u)) {
        cornerLatchDirection_ = 0;
    }
    if (ignoredBranchDir_ != 0 && (nowUs - ignoredBranchAt_ > LINE_BRANCH_IGNORE_US)) {
        ignoredBranchDir_ = 0;
    }
    if (finishApproachLatched_ && (nowUs - finishApproachLatchAt_ > LINE_FINISH_APPROACH_LATCH_US)) {
        finishApproachLatched_ = false;
    }
    // Time the parking run from the first white sample. The slow drivetrain
    // invalidates the former PWM-based distance estimate.
    if (finishBoxProbing_ && launchedFromBox_ && bars_ >= 3) {
        // A single stray eye deep inside the confirmed white box should not
        // restart the parking odometry.
        finishBoxTravelMm_ += std::max(0.0f, routeSpeedMmS_) * dt;
        if (nowUs - finishBoxStartedAt_ >= LINE_FINISH_BOX_BLANK_US || rawLine.blackCount >= 3) {
            output.fault = "FINISH_BOX";
            return output;
        }
        return driveFinishStraight(output, false);
    }
    if (sawAllBlack_ && (nowUs - allBlackAt_ > LINE_ALL_BLACK_T_WINDOW_US)) {
        sawAllBlack_ = false;
    }
    if (hexModeActive_ &&
        (nowUs - hexModeAt_ > LINE_HEX_MODE_HOLD_US ||
         hexStraightMm_ >= LINE_HEX_STRAIGHT_EXIT_MM ||
         courseStage_ >= 1)) {
        hexModeActive_ = false;
        hexStraightMm_ = 0.0f;
    }
    constexpr int hexSide = LINE_HEX_PREFER_RIGHT ? 1 : -1;
    if (finishBoxProbing_ && rawLine.reading != LineReading::Missing) {
        if (rawLine.blackCount >= 3 && nowUs - finishBoxStartedAt_ >= 220000u) {
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Tracking;
            output.fault = "FINISH_BOX";
            return output;
        }
        finishBoxProbing_ = false;
        finishBoxTravelMm_ = 0.0f;
    }
    runTimeUs_ = std::min(runTimeUs_ + dtUs, 600000000u);
    continuousBlankUs_ = digital && rawLine.reading == LineReading::Missing
        ? std::min(continuousBlankUs_ + dtUs, LINE_LOSS_LIMIT_US) : 0;
    if (!finishBoxProbing_ && continuousBlankUs_ >= LINE_LOSS_LIMIT_US) {
        output.fault = "LINE_LOST_TIMEOUT";
        return output;
    }

    LineObservation line = rawLine;
    if (digital) {
        const bool wasInverted = invertedZoneActive_;
        if (hasTwoCluster_ && (nowUs - lastTwoClusterAt_ > 50000u ||
                               (rawLine.sharpCorner && rawLine.blackCount == 4))) {
            hasTwoCluster_ = false;
        }
        if (!invertedZoneActive_ && !invertedZoneDone_ && launchedFromBox_ &&
            invertedActiveUs_ >= 250000u && (SENSOR5_DISABLED_4EYE_HOTFIX || nowUs - invertedExitedAt_ >= 400000u)) {
            invertedZoneDone_ = true;
        }
        const bool inDaoWindow = launchedFromBox_ && !invertedZoneDone_ && !hexModeActive_ &&
                                 !hexExitTaken_ && !pastDashes_ && courseStage_ == 0 &&
                                 runTimeUs_ > 800000u && runTimeUs_ < 30000000u;
        // Approach from a centered line. Cross a solid seam before fork detection.
        if (inDaoWindow && !invertedZoneActive_ && !interrupted_ && !branchCommitActive_ &&
            !cornerLatchDirection_ && !pendingBranchDir_ && line.blackCount == SENSOR_COUNT &&
            narrowLineUs_ >= LINE_STABLE_APPROACH_US && invertedBorderUs_ < 240000u) {
            invertedBorderUs_ += dtUs;
            ambiguity_ = false;
            return driveFinishStraight(output, false);
        }
        if (!invertedZoneActive_ && !invertedZoneDone_ && !hexExitTaken_ && hexExitPhase_ == 0 &&
            !pastDashes_ && courseStage_ == 0 &&
            (!hexModeActive_ || (launchedFromBox_ && runTimeUs_ < 3200000u))) {
            const bool recentTwoCluster = hasTwoCluster_ && (nowUs - lastTwoClusterAt_ <= 50000u);
            const bool wideWhite = inDaoWindow &&
                                   (line.blackCount == 3 || line.blackCount == 2) && isInvertedWhiteLinePattern(line.black);
            const bool fourEyeDao = SENSOR5_DISABLED_4EYE_HOTFIX && line.black[0] &&
                                    ((line.blackCount == 3 && line.black[3]) ||
                                     (inDaoWindow && !line.black[2] && (line.black[3] || line.black[1])));
            if ((((line.blackCount == 4 || wideWhite) && line.black[0] && line.black[4]) || fourEyeDao) &&
                (!recentTwoCluster || (inDaoWindow && !line.black[2])) && (launchedFromBox_ || !branchCommitActive_)) {
                invertedZoneActive_ = true;
                straightProbe_ = StraightProbe::None;
                pendingBranchDir_ = 0;
                sawAllBlack_ = false;
                cornerLatchDirection_ = 0;
                derivativeReady_ = false;
                pid_.reset();
                invertedBlankUs_ = 0;
                invertedActiveUs_ = 0;
                invertedBorderUs_ = 0;
                hexModeActive_ = false;
                wallEntry_ = false;
                hexYCount_ = 0;
                hexLeftCornerCount_ = 0;
                hexLeftCornerLatched_ = false;
                hexSinceLastYMm_ = 0.0f;
                hexSinceY2Mm_ = 0.0f;
                hexApexMm_ = 0.0f;
                hexLeftHoldUs_ = 0;
                hexExitTaken_ = false;
            }
        }
        if (invertedZoneActive_) {
            invertedActiveUs_ = std::min(invertedActiveUs_ + dtUs, 10000000u);
            const auto finishInverted = [&]() {
                invertedZoneActive_ = false;
                invertedExitedAt_ = nowUs;
            };
            if (line.blackCount == 0) {
                invertedBlankUs_ += dtUs;
                // Bridge a short white seam at the end of the inverted strip.
                if (!interrupted_ && invertedBlankUs_ <= 120000u && invertedActiveUs_ >= 150000u)
                    return driveFinishStraight(output, false);
                if (invertedBlankUs_ >= LINE_INVERTED_BLANK_EXIT_US) {
                    finishInverted();
                }
            } else {
                invertedBlankUs_ = 0;
                if constexpr (SENSOR5_DISABLED_4EYE_HOTFIX) {
                    unsigned white4 = 0, firstW = 4, lastW = 0;
                    for (std::size_t i = 0; i < 4; ++i) {
                        if (!line.black[i]) {
                            ++white4;
                            if (firstW == 4) firstW = static_cast<unsigned>(i);
                            lastW = static_cast<unsigned>(i);
                        }
                    }
                    if (line.blackCount >= 4) {
                        line.reading = LineReading::Missing;
                        line.black = {};
                        line.blackCount = 0;
                        line.clusterCount = 0;
                        line.signal = false;
                        line.outer = false;
                        line.sharpCorner = false;
                    } else if (!line.black[0] && !line.black[3]) {
                        finishInverted();
                    } else if (white4 == 1 || (white4 == 2 && lastW == firstW + 1)) {
                        SensorFrame invFrame{};
                        invFrame.rawAvailable = true;
                        for (std::size_t i = 0; i < 4; ++i) invFrame.active[i] = !line.black[i];
                        invFrame.active[4] = false;
                        line = observeLine(invFrame, SensorInputMode::DIGITAL_DO, LINE_BENCH_CALIBRATION);
                    } else if (line.black[0] && line.black[3] && line.blackCount >= 3) {
                        line.reading = LineReading::Missing;
                        line.black = {};
                        line.blackCount = 0;
                        line.clusterCount = 0;
                        line.signal = false;
                        line.outer = false;
                        line.sharpCorner = false;
                    }
                } else if (line.blackCount == SENSOR_COUNT) {
                    line.reading = LineReading::Missing;
                    line.black = {};
                    line.blackCount = 0;
                    line.clusterCount = 0;
                    line.signal = false;
                    line.outer = false;
                    line.sharpCorner = false;
                } else if (!line.black[0] && !line.black[4]) {
                    finishInverted();
                } else if (!line.black[2] && line.black[1] && line.black[3] &&
                           (line.black[0] != line.black[4])) {
                    finishInverted();
                    line.reading = LineReading::Position;
                    line.position = 0.0f;
                    line.signal = true;
                    line.confidence = 0.90f;
                    line.outer = false;
                    line.sharpCorner = false;
                } else if (isInvertedWhiteLinePattern(line.black)) {
                    SensorFrame invFrame{};
                    invFrame.rawAvailable = true;
                    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) invFrame.active[i] = !line.black[i];
                    line = observeLine(invFrame, SensorInputMode::DIGITAL_DO, LINE_BENCH_CALIBRATION);
                    // A wide white stripe can cover all three middle eyes.
                    if (rawLine.blackCount == 2 && rawLine.black[0] && rawLine.black[4]) {
                        line.position = 0;
                        line.outer = line.sharpCorner = false;
                        line.reading = LineReading::Position;
                    }
                } else if (line.black[0] && line.black[4] && line.blackCount >= 3) {
                    line.reading = LineReading::Missing;
                    line.black = {};
                    line.blackCount = 0;
                    line.clusterCount = 0;
                    line.signal = false;
                    line.outer = false;
                    line.sharpCorner = false;
                } else if (invertedActiveUs_ >= 150000u && (line.black[0] != line.black[4]) &&
                           line.blackCount >= 3) {
                    finishInverted();
                    line.reading = LineReading::Position;
                    line.position = 0.0f;
                    line.signal = true;
                    line.confidence = 0.85f;
                    line.outer = false;
                    line.sharpCorner = false;
                }
            }
        }
        const bool inDaoEntryWindow = inDaoWindow;
        const bool symmetricalYPre = !SENSOR5_DISABLED_4EYE_HOTFIX && !inDaoEntryWindow &&
                                     rawLine.black[1] && rawLine.black[2] && rawLine.black[3] &&
                                     !rawLine.black[0] && !rawLine.black[4];
        if (!wasInverted && !invertedZoneActive_ &&
            ((rawLine.clusterCount == 2 && !rawLine.black[2] && !rawLine.black[0] && !rawLine.black[4]) ||
             symmetricalYPre)) {
            hasTwoCluster_ = true;
            lastTwoClusterAt_ = nowUs;
        }
    }
    // A widening center stripe (01110) followed by two clusters identifies
    // a fork even when RUN started directly on the line, outside the box.
    const bool enteringFork = !launchedFromBox_ && forkApproach_ && !line.black[2] &&
                              line.clusterCount == 2 && line.black[1] && line.black[3];
    if (enteringFork) {
        pendingBranchDir_ = 0;
        pendingCenterClearUs_ = 0;
    }
    const bool wideCenter = line.blackCount == 3 && line.black[1] && line.black[2] && line.black[3];
    const bool skewedFork = line.sharpCorner && line.blackCount == 4 &&
                            (!pendingBranchDir_ || nowUs - pendingBranchAt_ < LINE_BRANCH_FILTER_US);
    const bool wideBorder = line.blackCount >= ALL_BLACK_COUNT && invertedBorderUs_ < LINE_FINISH_BORDER_HOLD_US;
    forkApproach_ = digital && !interrupted_ && !invertedZoneActive_ &&
                    (wideCenter || (forkApproach_ && (skewedFork || wideBorder)));
    if (rawLine.blackCount < ALL_BLACK_COUNT) invertedBorderUs_ = 0;
    if (rawLine.clusterCount != 2 || rawLine.reading == LineReading::Missing || rawLine.blackCount >= ALL_BLACK_COUNT) {
        branchCommitActive_ = false;
    }

    if (bumpCount_ > 0 && (nowUs - lastBumpExitUs_ > LINE_BUMP_BAR_PAIR_WINDOW_US)) {
        bumpCount_ = 0;
    }
    if (bumpFinishArmed_ && (nowUs - bumpFinishArmedAt_ > LINE_BUMP_FINISH_HOLD_US)) {
        bumpFinishArmed_ = false;
    }
    if (digital && !interrupted_ && !invertedZoneActive_ && !hexModeActive_ &&
        !finishBoxProbing_ && !(launchedFromBox_ && runTimeUs_ < 250000u)) {
        if (rawLine.blackCount >= ALL_BLACK_COUNT) {
            if (!bumpCrossActive_) {
                bumpCrossActive_ = true;
                bumpCrossStartUs_ = nowUs;
            }
        } else if (bumpCrossActive_) {
            if (rawLine.reading == LineReading::Position && !rawLine.sharpCorner && !rawLine.outer &&
                rawLine.black[2] && rawLine.blackCount <= 3 &&
                (nowUs - bumpCrossStartUs_ <= LINE_BUMP_BAR_MAX_US)) {
                bumpCrossActive_ = false;
                bumpCount_ = (bumpCount_ > 0 && (nowUs - lastBumpExitUs_ <= LINE_BUMP_BAR_PAIR_WINDOW_US))
                                 ? (bumpCount_ + 1)
                                 : 1;
                lastBumpExitUs_ = nowUs;
                if (!SENSOR5_DISABLED_4EYE_HOTFIX && bumpCount_ >= 2 && (!launchedFromBox_ || runTimeUs_ < 3000000u || pastDashes_)) {
                    bumpFinishArmed_ = true;
                    bumpFinishArmedAt_ = nowUs;
                    courseStage_ = 3;
                    finishApproachArmed_ = true;
                    finishApproachAt_ = nowUs;
                    finishApproachLatched_ = true;
                    finishApproachLatchAt_ = nowUs;
                }
            } else if (rawLine.reading == LineReading::Missing ||
                       (nowUs - bumpCrossStartUs_ > LINE_BUMP_BAR_MAX_US)) {
                bumpCrossActive_ = false;
            }
        }
    } else if (invertedZoneActive_ || hexModeActive_ || interrupted_) {
        bumpCrossActive_ = false;
    }

    const auto finishStep = [&](FollowOutput result, bool trackTravel) {
        if (trackTravel) {
            recordTravel(result, dt, settings);
            if (hexModeActive_ && straightUs_ > 0) {
                hexStraightMm_ += std::max(0.0f, (result.left + result.right) * 0.5f) *
                                  hrc::mmPerSecondPerPwm * dt;
            } else {
                hexStraightMm_ = 0.0f;
            }
        } else if (!hexModeActive_ || straightUs_ == 0) {
            hexStraightMm_ = 0.0f;
        }
        updateCourseStage(line, result, dtUs, settings);
        return result;
    };

    // Three distinct transverse bars precede the white finish box.
    const bool fullBar = line.blackCount >= ALL_BLACK_COUNT;
    if (launchedFromBox_ && runTimeUs_ >= 12000000u && fullBar && !onBar_ &&
        (!bars_ || nowUs - lastBarUs_ > 75000u)) {
        bars_ = bars_ && nowUs - lastBarUs_ <= 320000u ? std::min(3u, bars_ + 1) : 1;
        lastBarUs_ = nowUs;
    }
    onBar_ = fullBar;
    const bool barApproach = bars_ >= 3 && nowUs - lastBarUs_ <= 1100000u;
    const bool clearApproach = !pastDashes_ || noEdgeUs_ > 650000u;
    const bool inFinishApproach = barApproach ||
                                  (clearApproach && digital && !interrupted_ && finishApproachArmed_ &&
                                  ((nowUs - finishApproachAt_ <= LINE_FINISH_APPROACH_HOLD_US) ||
                                   (finishApproachLatched_ && (nowUs - finishApproachLatchAt_ <= LINE_FINISH_APPROACH_LATCH_US))));
    const bool inStartExitBorder = digital && !interrupted_ && launchedFromBox_ &&
                                   runTimeUs_ < 250000u;
    // With S5 absent a left elbow can also illuminate all four eyes.
    // A trailing S1..S3 edge before a blank distinguishes it from a bar.
    const bool leftElbow = SENSOR5_DISABLED_4EYE_HOTFIX && pastDashes_ &&
                           line.black[0] && line.black[1] && line.black[2] && !line.black[3];
    const bool crossingBar = !leftElbow && pastDashes_ && bars_ && nowUs - lastBarUs_ < 65000u;
    const bool allowFinishBorder = barApproach || crossingBar ||
                                   (inFinishApproach && speedBumpBars_ <= LINE_SPEED_BUMP_MAX_BARS &&
                                   (!launchedFromBox_ || speedBumpBars_ >= 1 || line.blackCount >= ALL_BLACK_COUNT));
    const bool holdThinBorder = (inStartExitBorder || allowFinishBorder) &&
                                finishBorderUs_ < LINE_FINISH_BORDER_HOLD_US;
    const bool borderPattern = line.reading == LineReading::Ambiguous || line.sharpCorner || line.blackCount >= 3 ||
                               (inFinishApproach && !inStartExitBorder && bars_ < 3 &&
                                (speedBumpBars_ >= 1 || finishBorderUs_ > 0) && line.outer);
    // The crossing after the dashed arc is straight. Bound the blind time
    // even if the whole sensor bank stays dark.
    const bool crossing = pastDashes_ && nowUs - lastDashAt_ < 1050000u && !interrupted_ &&
                          (line.blackCount >= 3 || line.clusterCount > 1);
    crossingUs_ = crossing ? std::min(crossingUs_ + dtUs, 1000000u) : 0;
    if (crossing && crossingUs_ <= LINE_AMBIGUITY_LIMIT_US) {
        output.base = base_ = std::min(120, settings.speed);
        derivativeReady_ = false;
        pid_.reset();
        return drive(output, 0, 0, nowUs, settings);
    }
    // Only a sustained, near-centered stripe permits straight travel without
    // steering feedback. A corner, fork or recovery must earn it again.
    // A slightly oblique transverse edge can light one side a tick early.
    // Only full black can use this grace period, never a blank after a corner.
    const bool black = line.blackCount >= ALL_BLACK_COUNT;
    const bool blank = line.reading == LineReading::Missing;
    // Cross a short solid black transition without searching for a turn.
    if (digital && invertedZoneActive_ && rawLine.blackCount == SENSOR_COUNT && !interrupted_) {
        invertedBorderUs_ += dtUs;
        if (invertedBorderUs_ <= 240000u) return driveFinishStraight(output, false);
    }
    // An acute right bend can briefly leave S3 alone before the stripe
    // disappears. Remember sustained S3+S4, but reject short straight-line jitter.
    if (SENSOR5_DISABLED_4EYE_HOTFIX && digital) {
        if (line.black[2] && line.black[3] && line.blackCount == 2) {
            rightPairUs_ = std::min(100000u, rightPairUs_ + dtUs);
            rightPairAt_ = nowUs;
        } else {
            if (blank && !interrupted_ && !invertedZoneActive_ && !hexModeActive_ &&
                !inFinishApproach && rightPairUs_ >= 20000u && nowUs - rightPairAt_ <= 15000u) {
                direction_ = digitalEdgeDirection_ = INVERT_PID_ERROR ? -1 : 1;
                digitalEdgeAt_ = nowUs;
                lastOuter_ = lastSharpCorner_ = true;
                narrowLineUs_ = 0;
            }
            if (blank || !line.black[2] || line.blackCount != 1 || nowUs - rightPairAt_ > dtUs)
                rightPairUs_ = 0;
        }
    }
    const bool skewedEntry = black && pendingBranchDir_ && pendingBranchContiguous_ &&
                             blackEntryGraceUs_ >= dtUs;
    const bool stableApproach = narrowLineUs_ >= LINE_STABLE_APPROACH_US;
    const bool narrow = digital && !interrupted_ && !invertedZoneActive_ &&
                        line.reading == LineReading::Position && line.black[2] &&
                        line.blackCount <= 2 && !line.outer;
    narrowLineUs_ = narrow ? std::min(narrowLineUs_ + dtUs, LINE_STABLE_APPROACH_US) : 0;
    if (line.sharpCorner && line.black[2]) {
        blackEntryGraceUs_ = stableApproach ? 2 * LINE_PERIOD_US :
                             (blackEntryGraceUs_ > dtUs ? blackEntryGraceUs_ - dtUs : 0);
    } else {
        blackEntryGraceUs_ = 0;
    }
    if ((straightProbe_ == StraightProbe::Black && !black) ||
        (straightProbe_ == StraightProbe::Gap && !blank)) straightProbe_ = StraightProbe::None;
    if (holdThinBorder && borderPattern) {
        if (inFinishApproach && !inStartExitBorder && !inSpeedBumpBar_) {
            inSpeedBumpBar_ = true;
            ++speedBumpBars_;
            if (courseStage_ == 3) {
                finishApproachLatched_ = true;
                finishApproachLatchAt_ = nowUs;
            }
        }
        finishBorderUs_ += dtUs;
        ambiguity_ = false;
        straightUs_ = 0;
        finishMarkerUs_ = 0;
        pendingBranchDir_ = 0;
        pendingCenterClearUs_ = 0;
        sawAllBlack_ = false;
        return driveFinishStraight(output, false, inStartExitBorder && !inFinishApproach);
    }

    const bool hexWallPattern = rawLine.blackCount >= ALL_BLACK_COUNT ||
                                (launchedFromBox_ && invertedZoneDone_ && !hexModeActive_ &&
                                 !hexExitTaken_ && rawLine.blackCount >= 4);
    if (digital && !invertedZoneActive_ && hexWallPattern &&
        !finishBoxProbing_ && !inStartExitBorder && !inFinishApproach) {
        sawAllBlack_ = true;
        allBlackAt_ = nowUs;
    }

    const bool hexEligible = !hexExitTaken_ && !pastDashes_ &&
                             (launchedFromBox_
                                  ? (runTimeUs_ < 800000u || invertedZoneDone_)
                                  : runTimeUs_ >= LINE_HEX_ENABLE_MIN_RUN_US);

    // Leave START, inverted zones, mapped corners and the white finish box
    // to their own handlers. Never re-arm on a continuous blank or black patch.
    // After the inverted stripe, a full bar followed by white is the
    // hexagon entry. Let the T handler see it before the gap probe.
    const bool approachingHex = hexEligible &&
                                (invertedZoneDone_ || hexModeActive_) && sawAllBlack_;
    if (!approachingHex && (stableApproach || skewedEntry) && !interrupted_ && !inFinishApproach && !inStartExitBorder &&
        !invertedZoneActive_ && !finishBoxProbing_ && (!pendingBranchDir_ || skewedEntry) &&
        !(launchedFromBox_ && pastDashes_ && courseStage_ < 3) &&
        !(SENSOR5_DISABLED_4EYE_HOTFIX && blank && lastError_ >= 0.4f) &&
        (!launchedFromBox_ || routeSegment_ > 1) && (black || (blank && !pastDashes_))) {
        if (!skewedEntry) pendingBranchDir_ = 0;
        pendingCenterClearUs_ = 0;
        straightProbe_ = black ? StraightProbe::Black : StraightProbe::Gap;
        probeStartedAt_ = nowUs;
        probeTravelMm_ = 0;
        straightUs_ = 0;
        derivativeReady_ = false;
        pid_.reset();
        if (blank) {
            gapBridging_ = true;
            gapStartedAt_ = nowUs;
        }
    }
    if (straightProbe_ != StraightProbe::None) {
        const unsigned elapsed = nowUs - probeStartedAt_;
        if (elapsed) probeTravelMm_ += std::max(0.0f, routeSpeedMmS_) * dt;
        const bool lateMarker = runTimeUs_ >= LINE_FINISH_MARKER_MIN_RUN_US &&
                                effectiveTravel_ >= LINE_FINISH_MARKER_MIN_TRAVEL;
        if (black && (probeTravelMm_ >= LINE_DARK_FINISH_MM ||
                      (!launchedFromBox_ && lateMarker && elapsed + dtUs >= LINE_FINISH_MARKER_US))) {
            base_ = 0;
            motorSigns_ = {};
            output.fault = "FINISH_MARKER";
            return output;
        }
        if (elapsed < (black ? 220000u : LINE_STRAIGHT_BRIDGE_MAX_US)) {
            base_ = std::min(settings.speed, LINE_FINISH_BOX_PARK_PWM);
            output.state = FollowState::Tracking;
            output.base = base_;
            return drive(output, 0, 0, nowUs, settings);
        }
        straightProbe_ = StraightProbe::None;
    }

    if (digital && !invertedZoneActive_) {
        const unsigned neededLeftForY = (hexYCount_ == 0) ? 2u : 1u;
        const float minHexYTravelMm = (hexYCount_ == 0) ? 380.0f : 320.0f;
        const bool hexYTravelReady = !wallEntry_ ||
                                     (hexLeftCornerCount_ >= neededLeftForY &&
                                      hexSinceLastYMm_ >= minHexYTravelMm &&
                                      hexSinceLastYMm_ - hexApexMm_ >= 165.0f) ||
                                     hexSinceLastYMm_ >= 780.0f;
        if (line.reading == LineReading::Missing && sawAllBlack_ &&
            (nowUs - allBlackAt_ <= LINE_ALL_BLACK_T_WINDOW_US) &&
            !inFinishApproach && !finishBoxProbing_ && !inStartExitBorder &&
            hexEligible && courseStage_ < 3) {
            const bool hasPending = !approachingHex && (!launchedFromBox_ || runTimeUs_ < 3000000u) && pendingBranchDir_ != 0 &&
                                    (nowUs - pendingBranchAt_ <= LINE_BRANCH_CORNER_WINDOW_US);
            const int turnDir = hexModeActive_ ? hexSide
                                               : (hasPending ? pendingBranchDir_ : hexSide);
            if (!hexModeActive_) {
                if (!hasPending) {
                    hexModeActive_ = true;
                    hexModeAt_ = nowUs;
                    wallEntry_ = true;
                    hexYCount_ = 0;
                    lastHexYAt_ = nowUs;
                    hexLeftCornerCount_ = 0;
                    lastHexLeftCornerAt_ = 0;
                    hexLeftCornerLatched_ = false;
                    hexSinceY2Mm_ = 0.0f;
                    hexSinceLastYMm_ = 0.0f;
                    hexApexMm_ = 0.0f;
                    hexLeftHoldUs_ = 0;
                    hexExitEdgeConfirmUs_ = 0;
                    hexStraightMm_ = 0.0f;
                    hexExitTaken_ = false;
                }
            } else {
                hexModeAt_ = nowUs;
                hexStraightMm_ = 0.0f;
                if (hexYCount_ >= 2 && wallEntry_ &&
                    ((hexLeftCornerCount_ >= 2 && hexSinceY2Mm_ >= 380.0f &&
                      hexSinceY2Mm_ - hexApexMm_ >= 55.0f) ||
                     hexSinceY2Mm_ >= 720.0f)) {
                    hexExitTaken_ = true;
                    hexModeActive_ = false;
                    hexStraightMm_ = 0.0f;
                    hexExitPhase_ = 2;
                    hexExitStartUs_ = nowUs;
                    hexExitSawLeft_ = true;
                    hexExitSawBlankOrEdge_ = true;
                    hexExitReversing_ = false;
                    invertedBorderUs_ = 0;
                } else if (hexYTravelReady && nowUs - lastHexYAt_ >= 450000u) {
                    ++hexYCount_;
                    lastHexYAt_ = nowUs;
                    hexLeftCornerCount_ = 0;
                    lastHexLeftCornerAt_ = 0;
                    hexLeftCornerLatched_ = false;
                    hexSinceLastYMm_ = 0.0f;
                    hexApexMm_ = 0.0f;
                    hexLeftHoldUs_ = 0;
                    if (hexYCount_ == 2) {
                        hexSinceY2Mm_ = 0.0f;
                    }
                }
            }
            const int steerDir = INVERT_PID_ERROR ? -turnDir : turnDir;
            direction_ = steerDir;
            digitalEdgeDirection_ = steerDir;
            digitalEdgeAt_ = nowUs;
            cornerLatchDirection_ = steerDir;
            cornerLatchAt_ = nowUs;
            lastOuter_ = true;
            lastSharpCorner_ = true;
            sawAllBlack_ = false;
            pendingBranchDir_ = 0;
            pendingCenterClearUs_ = 0;
            gapBridging_ = false;
            curvedGapActive_ = false;
        }
        // Track travel & opposite-side corners across Hex 1-3 so Y/exit detection
        // stays robust under 20-30% battery loss and high motor lag.
        if (hexModeActive_) {
            const float stepMm = std::max(0.0f, routeSpeedMmS_) * dt;
            hexSinceLastYMm_ += stepMm;
            if (hexYCount_ >= 2) {
                hexSinceY2Mm_ += stepMm;
            }
        }
        if (hexModeActive_) {
            const bool singleLeft = line.clusterCount == 1 && line.position * hexSide <= -0.95f;
            const bool hardLeft = line.clusterCount == 1 && line.position * hexSide <= -1.35f;
            const int hexLeftDir = INVERT_PID_ERROR ? hexSide : -hexSide;
            const bool searchLeft = interrupted_ && direction_ == hexLeftDir && line.reading == LineReading::Missing;
            if (singleLeft) {
                lastHexOuter_ = nowUs;
                hexLeftHoldUs_ = std::min(hexLeftHoldUs_ + dtUs, 100000u);
            } else {
                hexLeftHoldUs_ = 0;
            }
            const bool sawLeftCorner = hardLeft || hexLeftHoldUs_ >= 20000u || searchLeft;
            const float minCornerMm = (hexYCount_ == 0) ? 35.0f : 120.0f;
            const unsigned minCornerUs = (hexYCount_ == 0) ? 120000u : 250000u;
            if (sawLeftCorner &&
                hexSinceLastYMm_ >= minCornerMm &&
                nowUs - lastHexYAt_ >= minCornerUs &&
                !hexLeftCornerLatched_ &&
                (hexLeftCornerCount_ == 0 || nowUs - lastHexLeftCornerAt_ >= 250000u)) {
                ++hexLeftCornerCount_;
                lastHexLeftCornerAt_ = nowUs;
                const unsigned targetApexCorners = (hexYCount_ == 1) ? 1u : 2u;
                if (hexLeftCornerCount_ == targetApexCorners) {
                    hexApexMm_ = (hexYCount_ >= 2) ? hexSinceY2Mm_ : hexSinceLastYMm_;
                }
                hexLeftCornerLatched_ = true;
            } else if (line.clusterCount == 1 && line.position * hexSide >= -0.25f) {
                hexLeftCornerLatched_ = false;
            }
        } else {
            hexLeftHoldUs_ = 0;
        }
        // At a shared Y keep steering toward the selected side while the opposite
        // wall sweeps over the array. The final T uses a closed-loop 2-phase turn.
        const bool ySplit = line.clusterCount == 2 && !line.black[2] &&
                            line.blackCount >= (wallEntry_ ? 3u : 2u);
        const bool sideWall = (SENSOR5_DISABLED_4EYE_HOTFIX && hexSide > 0)
                                  ? (line.black[1] && line.black[2] && line.black[3] && !line.black[0])
                                  : (hexSide > 0 ? line.black[2] && line.black[3] && line.black[4] && !line.black[0]
                                                 : line.black[2] && line.black[1] && line.black[0] && !line.black[4]);
        const bool exitReady = (nowUs - lastHexOuter_ < 900000u) || (hexSinceY2Mm_ >= 420.0f);
        const bool pastApexRegion = wallEntry_ &&
                                    ((hexLeftCornerCount_ >= 2 && hexSinceY2Mm_ >= 380.0f &&
                                      hexSinceY2Mm_ - hexApexMm_ >= 55.0f) ||
                                     hexSinceY2Mm_ >= 720.0f) &&
                                    (nowUs - lastHexOuter_ < 900000u);
        const bool sideWall4Exit = SENSOR5_DISABLED_4EYE_HOTFIX && hexSide > 0 && pastApexRegion &&
                                   line.black[2] && line.black[3] && !line.black[0];
        const bool onExitWallRegion = wallEntry_ &&
                                      ((hexLeftCornerCount_ >= 2 && hexSinceY2Mm_ >= 400.0f) ||
                                       (hexSinceY2Mm_ >= 500.0f && exitReady));
        const bool wideExitWall = (pastApexRegion || onExitWallRegion) &&
                                  (line.blackCount >= ALL_BLACK_COUNT ||
                                   (hexSide > 0 ? (line.black[3] && line.black[4] && (line.black[0] || line.black[2]))
                                                : (line.black[0] && line.black[1] && (line.black[4] || line.black[2]))));
        const bool overshotOuter = onExitWallRegion && (nowUs - lastHexOuter_ <= 380000u) &&
                                   (hexSide > 0 ? (!line.black[2] && line.black[3] && line.black[4] && !line.black[0] && !line.black[1])
                                                : (!line.black[2] && line.black[0] && line.black[1] && !line.black[3] && !line.black[4]));
        const bool exitCandidate = (pastApexRegion && (sideWall || sideWall4Exit || wideExitWall)) || overshotOuter;
        if (hexModeActive_ && !interrupted_ && hexYCount_ >= 2 && nowUs - lastHexYAt_ > 350000u && exitCandidate) {
            hexExitEdgeConfirmUs_ = std::min(hexExitEdgeConfirmUs_ + dtUs, 100000u);
        } else {
            hexExitEdgeConfirmUs_ = 0;
        }
        // On a slow chassis odometry can miss the apex. A visible left fork
        // is sufficient, even when a preceding Y was not counted.
        const bool leftFork = !LINE_HEX_PREFER_RIGHT && (sideWall ||
            (line.clusterCount == 2 && line.black[0] && (line.black[2] || line.black[3] || line.black[4])));
        const bool exitTrigger = leftFork || (wallEntry_
                                     ? ((pastApexRegion && (sideWall || sideWall4Exit || wideExitWall)) ||
                                        (overshotOuter && hexExitEdgeConfirmUs_ >= 10000u))
                                     : (sideWall && exitReady));
        const unsigned yRefractoryUs = leftFork ? 250000u : 350000u;
        if (hexModeActive_ && !interrupted_ && hexExitPhase_ == 0 && nowUs - lastHexYAt_ > yRefractoryUs &&
            ((hexYCount_ < 2 && (leftFork || (hexYTravelReady && (ySplit || sideWall)))) ||
             (hexYCount_ >= 2 && exitTrigger))) {
            const bool exit = hexYCount_ >= 2 && exitTrigger;
            if (exit) {
                hexExitTaken_ = true;
                hexModeActive_ = false;
                hexStraightMm_ = 0.0f;
                hexExitEdgeConfirmUs_ = 0;
                if (wallEntry_) {
                    hexExitPhase_ = 1;
                    hexExitStartUs_ = nowUs;
                    hexExitSawLeft_ = false;
                    hexExitSawBlankOrEdge_ = false;
                    hexExitReversing_ = overshotOuter;
                    invertedBorderUs_ = 0;
                } else {
                    hexTurnUs_ = 95000u;
                    extendHexExit_ = false;
                }
            } else {
                hexTurnUs_ = 65000u;
                hexYTurnElapsedUs_ = 0;
                extendHexExit_ = false;
                ++hexYCount_;
                lastHexYAt_ = nowUs;
                hexLeftCornerCount_ = 0;
                lastHexLeftCornerAt_ = 0;
                hexLeftCornerLatched_ = false;
                hexSinceLastYMm_ = 0.0f;
                hexApexMm_ = 0.0f;
                hexLeftHoldUs_ = 0;
                if (hexYCount_ == 2) {
                    hexSinceY2Mm_ = 0.0f;
                }
            }
        }
        if (hexExitPhase_ > 0 && !interrupted_) {
            const unsigned elapsed = nowUs - hexExitStartUs_;
            const bool oppOuter = hexSide > 0 ? line.black[0] : line.black[4];
            const bool oppInner = hexSide > 0 ? line.black[1] : line.black[3];
            const bool sameInner = hexSide > 0 ? (SENSOR5_DISABLED_4EYE_HOTFIX ? line.black[2] : line.black[3]) : line.black[1];
            const bool sameOuter = hexSide > 0 ? (SENSOR5_DISABLED_4EYE_HOTFIX ? line.black[3] : line.black[4]) : line.black[0];
            if (oppOuter && (SENSOR5_DISABLED_4EYE_HOTFIX || (elapsed >= 20000u && line.blackCount < ALL_BLACK_COUNT)) &&
                (sameOuter || !sameInner)) {
                hexExitSawLeft_ = true;
            }
            if (hexExitPhase_ == 1) {
                if (line.blackCount == 0) {
                    hexExitPhase_ = 2;
                    hexExitSawBlankOrEdge_ = true;
                } else if (elapsed >= 45000u && hexExitSawLeft_ && !oppOuter && !oppInner &&
                           (SENSOR5_DISABLED_4EYE_HOTFIX ? sameOuter :
                            (!line.black[2] && (sameInner || sameOuter)))) {
                    hexExitPhase_ = 2;
                }
            }
            if (hexExitPhase_ == 2) {
                if (sameOuter) hexExitSawBlankOrEdge_ = true;
                const bool acquired = elapsed >= 70000u && !oppOuter && !sameOuter &&
                                      (line.black[2] || (hexExitSawBlankOrEdge_ &&
                                                         (SENSOR5_DISABLED_4EYE_HOTFIX ? line.black[1] : sameInner)));
                if (acquired || elapsed >= 550000u) {
                    hexExitPhase_ = 0;
                    hexExitSawLeft_ = false;
                    hexExitSawBlankOrEdge_ = false;
                    hexExitReversing_ = false;
                    pendingBranchDir_ = 0;
                    ignoredBranchDir_ = 0;
                    cornerLatchDirection_ = 0;
                    derivativeReady_ = false;
                    straightUs_ = 0;
                    pid_.reset();
                }
            }
            if (hexExitPhase_ > 0) {
                dashCount_ = 0;
                pendingBranchDir_ = 0;
                pendingCenterClearUs_ = 0;
                sawAllBlack_ = false;
                ambiguity_ = false;
                straightUs_ = 0;
                curvedGapEligible_ = false;
                invertedBorderUs_ = 0;
                direction_ = INVERT_PID_ERROR ? -hexSide : hexSide;
                digitalEdgeDirection_ = direction_;
                digitalEdgeAt_ = nowUs;
                lastOuter_ = true;
                lastSharpCorner_ = true;
                output.error = direction_ * 2.0f;
                derivativeReady_ = false;
                pid_.reset();
                if (hexExitPhase_ == 1 &&
                    (hexExitReversing_ || (!line.black[2] && sameInner && sameOuter && elapsed < 70000u))) {
                    base_ = output.base = 20;
                    return finishStep(drive(output, direction_ * 95, 120, nowUs, settings), true);
                }
                if (hexExitPhase_ == 2 && line.blackCount == 0) {
                    base_ = output.base = 25;
                    return finishStep(drive(output, direction_ * 95, 120, nowUs, settings), true);
                }
                base_ = output.base = 85;
                return finishStep(drive(output, direction_ * 85, 0, nowUs, settings), true);
            }
        }
        if (hexTurnUs_ && !interrupted_) {
            if (!hexExitTaken_) {
                hexYTurnElapsedUs_ = std::min(hexYTurnElapsedUs_ + dtUs, 500000u);
                const bool cleanBranch = hexYTurnElapsedUs_ >= 25000u &&
                                         line.reading == LineReading::Position &&
                                         !line.outer && !line.sharpCorner && line.blackCount <= 2;
                if (cleanBranch) {
                    hexTurnUs_ = 0;
                } else {
                    const bool oppEdge = hexSide > 0 ? line.black[0] : line.black[4];
                    const bool stillInSplit = line.clusterCount == 2 || line.blackCount >= 3 || oppEdge;
                    if (hexTurnUs_ <= dtUs && stillInSplit && hexYTurnElapsedUs_ < 135000u) {
                        hexTurnUs_ = 2 * dtUs;
                    }
                }
            }
            if (hexTurnUs_) {
                hexTurnUs_ = hexTurnUs_ > dtUs ? hexTurnUs_ - dtUs : 0;
                pendingBranchDir_ = 0;
                direction_ = INVERT_PID_ERROR ? -hexSide : hexSide;
                lastOuter_ = true;
                lastSharpCorner_ = true;
                // Carry forward speed through the Y so S4 can reach the new stripe.
                base_ = output.base = SENSOR5_DISABLED_4EYE_HOTFIX ? 55 : 25;
                output.error = direction_ * 2.0f;
                derivativeReady_ = false;
                pid_.reset();
                if (hexExitTaken_) {
                    digitalEdgeDirection_ = direction_;
                    digitalEdgeAt_ = nowUs;
                    curvedGapEligible_ = false;
                    output.base = base_ = 20;
                    return finishStep(drive(output, direction_ * 90, 120, nowUs, settings), true);
                }
                return finishStep(drive(output, direction_ * (SENSOR5_DISABLED_4EYE_HOTFIX ? 95 : 105), 100, nowUs, settings), true);
            }
        }
        if (pendingBranchDir_ != 0) {
            const bool withinCornerWindow = nowUs - pendingBranchAt_ <= LINE_BRANCH_CORNER_WINDOW_US;
            const bool outerEdgeOnly = line.blackCount > 0 && !line.black[1] && !line.black[2] && !line.black[3] &&
                                       (pendingBranchDir_ < 0 ? (line.black[0] && !line.black[4])
                                                              : (line.black[4] && !line.black[0]));
            const bool outerTwoLostCenter = line.blackCount > 0 &&
                                            (pendingBranchDir_ < 0
                                                 ? (line.black[0] && !line.black[2] && !line.black[3] && !line.black[4])
                                                 : (line.black[4] && !line.black[0] && !line.black[1] && !line.black[2]));
            if (line.reading == LineReading::Missing && withinCornerWindow) {
                const bool recentCurvedGap = !pastDashes_ && (curvedGapActive_ ||
                                             (hasCurvedGap_ && (nowUs - lastCurvedGapAt_ <= LINE_CURVE_GAP_RECENT_US)));
                if (pendingBranchDir_ > 0 && recentCurvedGap) {
                    ignoredBranchDir_ = pendingBranchDir_;
                    ignoredBranchAt_ = nowUs;
                    pendingBranchDir_ = 0;
                    pendingCenterClearUs_ = 0;
                    lastOuter_ = false;
                    lastSharpCorner_ = false;
                } else {
                    const int steerDir = INVERT_PID_ERROR ? -pendingBranchDir_ : pendingBranchDir_;
                    direction_ = steerDir;
                    digitalEdgeDirection_ = steerDir;
                    digitalEdgeAt_ = nowUs;
                    cornerLatchDirection_ = steerDir;
                    cornerLatchAt_ = nowUs;
                    lastOuter_ = true;
                    lastSharpCorner_ = true;
                    pendingBranchDir_ = 0;
                    pendingCenterClearUs_ = 0;
                }
            } else if (withinCornerWindow && (outerEdgeOnly || outerTwoLostCenter)) {
                const bool recentCurvedGap = !pastDashes_ && (curvedGapActive_ ||
                                             (hasCurvedGap_ && (nowUs - lastCurvedGapAt_ <= LINE_CURVE_GAP_RECENT_US)));
                if (pendingBranchDir_ > 0 && recentCurvedGap) {
                    ignoredBranchDir_ = pendingBranchDir_;
                    ignoredBranchAt_ = nowUs;
                    pendingBranchDir_ = 0;
                    pendingCenterClearUs_ = 0;
                    lastOuter_ = false;
                    lastSharpCorner_ = false;
                    line.reading = LineReading::Missing;
                } else {
                    const int steerDir = INVERT_PID_ERROR ? -pendingBranchDir_ : pendingBranchDir_;
                    direction_ = steerDir;
                    digitalEdgeDirection_ = steerDir;
                    digitalEdgeAt_ = nowUs;
                    cornerLatchDirection_ = steerDir;
                    cornerLatchAt_ = nowUs;
                    lastOuter_ = true;
                    lastSharpCorner_ = outerEdgeOnly;
                    pendingBranchDir_ = 0;
                    pendingCenterClearUs_ = 0;
                }
            } else if (line.reading == LineReading::Position && !line.outer && !line.sharpCorner && line.black[2]) {
                pendingCenterClearUs_ += dtUs;
                if ((nowUs - pendingBranchAt_ >= LINE_BRANCH_FILTER_US) && pendingCenterClearUs_ >= 10000u) {
                    ignoredBranchDir_ = pendingBranchDir_;
                    ignoredBranchAt_ = nowUs;
                    pendingBranchDir_ = 0;
                    pendingCenterClearUs_ = 0;
                }
            } else {
                pendingCenterClearUs_ = 0;
            }
        }

        // Post-hex straight X-crossing guard: never turn left onto the diagonal.
        if (launchedFromBox_ && hexExitTaken_ && hexExitPhase_ == 0 && !pastDashes_ &&
            dashCount_ == 0 && !interrupted_ &&
            (nowUs - hexExitStartUs_ >= 500000u) && (nowUs - hexExitStartUs_ <= 3000000u)) {
            if (line.clusterCount == 2 && line.black[0] && (line.black[3] || line.black[4])) {
                ignoredBranchDir_ = -1;
                ignoredBranchAt_ = nowUs;
                line.reading = LineReading::Position;
                line.position = line.rightClusterPos;
                line.confidence = std::max(line.confidence, 0.85f);
                line.signal = true;
                line.outer = std::abs(line.rightClusterPos) >= 1.4f;
                line.sharpCorner = false;
            } else if (line.blackCount >= 3 && (line.black[2] || line.black[3]) && line.black[0]) {
                ignoredBranchDir_ = -1;
                ignoredBranchAt_ = nowUs;
            }
        }

        // Dashed arc guard: ignore right-side radial STOP spokes so the robot stays on the outer arc.
        if (launchedFromBox_ && !pastDashes_ && dashCount_ >= 2 &&
            nowUs - lastDashAt_ < 320000u && !interrupted_ &&
            line.black[4] && (line.black[1] || line.black[2]) && line.blackCount < ALL_BLACK_COUNT) {
            ignoredBranchDir_ = 1;
            ignoredBranchAt_ = nowUs;
        }

        if (ignoredBranchDir_ != 0 && !interrupted_ && line.blackCount > 0 && line.blackCount < ALL_BLACK_COUNT) {
            if (line.clusterCount == 2) {
                const float chosenPos = ignoredBranchDir_ > 0 ? line.leftClusterPos : line.rightClusterPos;
                line.reading = LineReading::Position;
                line.position = chosenPos;
                line.confidence = std::max(line.confidence, 0.85f);
                line.signal = true;
                line.outer = std::abs(chosenPos) >= 1.4f;
                line.sharpCorner = false;
            } else if (ignoredBranchDir_ < 0 ? (line.black[0] && (line.black[2] || line.black[3] || line.black[4]))
                                             : (line.black[4] && (line.black[0] || line.black[1] || line.black[2]))) {
                line = stripIgnoredOuterEye(line, ignoredBranchDir_);
            }
        }

        bool contiguousBranch = false;
        int triggerDir = (!interrupted_ && !settling_ && !enteringFork && !branchCommitActive_ && cornerLatchDirection_ == 0 &&
                          line.blackCount < ALL_BLACK_COUNT)
                             ? classifyBranchTrigger(line, contiguousBranch)
                             : 0;
        if (triggerDir != 0 && triggerDir == ignoredBranchDir_) triggerDir = 0;
        if (triggerDir != 0 && hexModeActive_) {
            const int exitDir = hexSide;
            if (!hexExitTaken_ && contiguousBranch && triggerDir == exitDir && (!wallEntry_ || hexYCount_ < 2 || exitReady)) {
                triggerDir = 0;
                if (!wallEntry_ &&
                    ((hexYCount_ >= 2 && (nowUs - lastHexYAt_ >= 350000u)) ||
                     (nowUs - hexModeAt_ >= 2000000u))) {
                    hexExitTaken_ = true;
                    hexModeActive_ = false;
                    hexStraightMm_ = 0.0f;
                }
            } else if (line.clusterCount == 2 && !line.black[2] && ignoredBranchDir_ == 0) {
                triggerDir = 0;
            }
        }
        const bool branchActive = triggerDir != 0 &&
                                  (pendingBranchDir_ != 0 || (!lastOuter_ && std::abs(lastError_) <= 1.05f));
        if (branchActive) {
            pendingCenterClearUs_ = 0;
            if (pendingBranchDir_ != triggerDir) {
                pendingBranchDir_ = triggerDir;
                pendingBranchAt_ = nowUs;
                pendingBranchContiguous_ = contiguousBranch;
            } else if (!contiguousBranch) {
                pendingBranchContiguous_ = false;
            }
            const unsigned branchElapsed = nowUs - pendingBranchAt_;
            const unsigned holdLimit = pendingBranchContiguous_ ? LINE_BRANCH_PROBE_MAX_US : LINE_BRANCH_FILTER_US;
            if (branchElapsed < holdLimit) {
                noEdgeUs_ = 0;
                inSpeedBumpBar_ = false;
                finishBorderUs_ = 0;
                gapBridging_ = false;
                ambiguity_ = false;
                finishBoxProbing_ = false;
                finishMarkerUs_ = 0;
                hasValidHistory_ = true;
                curvedGapActive_ = false;
                straightUs_ = 0;
                output.state = FollowState::Tracking;
                output.error = 0.0f;
                // Keep rolling during branch confirmation. A brake pulse can
                // strand the high-friction wheel before reaching the corner.
                const float target = std::min(settings.speed * 0.72f, static_cast<float>(LINE_CORNER_PROBE_PWM));
                base_ = target;
                output.base = base_;
                const float bound = steeringLimit(wheelCeiling(settings), 0);
                pid_.configure({settings.kp, settings.ki, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, 0, nowUs, settings), true);
            }
            if (pendingBranchContiguous_) {
                const int steerDir = INVERT_PID_ERROR ? -triggerDir : triggerDir;
                direction_ = steerDir;
                digitalEdgeDirection_ = steerDir;
                digitalEdgeAt_ = nowUs;
                cornerLatchDirection_ = steerDir;
                cornerLatchAt_ = nowUs;
                lastOuter_ = true;
                lastSharpCorner_ = true;
            }
            pendingBranchDir_ = 0;
            pendingCenterClearUs_ = 0;
            if (!pendingBranchContiguous_) {
                ignoredBranchDir_ = triggerDir;
                ignoredBranchAt_ = nowUs;
                if (line.clusterCount == 2) {
                    const float chosenPos = ignoredBranchDir_ > 0 ? line.leftClusterPos : line.rightClusterPos;
                    line.reading = LineReading::Position;
                    line.position = chosenPos;
                    line.confidence = std::max(line.confidence, 0.85f);
                    line.signal = true;
                    line.outer = std::abs(chosenPos) >= 1.4f;
                    line.sharpCorner = false;
                } else {
                    line = stripIgnoredOuterEye(line, ignoredBranchDir_);
                }
            }
        } else if (!line.outer && !line.sharpCorner && line.reading == LineReading::Position &&
                   std::abs(line.position) <= 0.6f) {
            if (pendingBranchDir_ != 0 &&
                (nowUs - pendingBranchAt_ >= LINE_BRANCH_FILTER_US) && pendingCenterClearUs_ >= 10000u) {
                pendingBranchDir_ = 0;
                pendingCenterClearUs_ = 0;
            }
        }

        // An off-center Y can start with 01011 or 11010, also valid STOP patterns.
        const bool boxSplit = hexEligible && (line.reading == LineReading::Ambiguous || (hexModeActive_ && !line.black[2]));
        const bool blockHexCommitNoise = SENSOR5_DISABLED_4EYE_HOTFIX && launchedFromBox_ &&
                                         (line.blackCount < 3 ||
                                          (invertedZoneDone_ && !hexModeActive_ && line.blackCount < 4));
        if (!interrupted_ && !blockHexCommitNoise && (boxSplit || enteringFork || branchCommitActive_) &&
            line.clusterCount == 2 && line.blackCount < ALL_BLACK_COUNT) {
            if (!branchCommitActive_) {
                branchCommitActive_ = true;
                branchCommitStartedAt_ = nowUs;
                branchCommitSide_ = hexSide;
            }
            const bool wasHexMode = hexModeActive_;
            const bool allowHexMode = !hexExitTaken_ &&
                                      (!launchedFromBox_ || runTimeUs_ < 800000u || invertedZoneDone_);
            if (allowHexMode) {
                hexModeActive_ = true;
                hexModeAt_ = nowUs;
                hexStraightMm_ = 0.0f;
                if (!wasHexMode && launchedFromBox_ && invertedZoneDone_) {
                    wallEntry_ = true;
                    hexYCount_ = 0;
                    lastHexYAt_ = nowUs;
                    hexLeftCornerCount_ = 0;
                    lastHexLeftCornerAt_ = 0;
                    hexLeftCornerLatched_ = false;
                    hexSinceY2Mm_ = 0.0f;
                    hexSinceLastYMm_ = 0.0f;
                    hexApexMm_ = 0.0f;
                    hexLeftHoldUs_ = 0;
                    hexExitEdgeConfirmUs_ = 0;
                } else if (wallEntry_ ? (hexYTravelReady && nowUs - lastHexYAt_ >= 450000u)
                                      : (hexYCount_ == 0 || (nowUs - lastHexYAt_ >= 200000u))) {
                    ++hexYCount_;
                    lastHexYAt_ = nowUs;
                    hexLeftCornerCount_ = 0;
                    lastHexLeftCornerAt_ = 0;
                    hexLeftCornerLatched_ = false;
                    hexSinceLastYMm_ = 0.0f;
                    hexApexMm_ = 0.0f;
                    hexLeftHoldUs_ = 0;
                    if (hexYCount_ == 2) {
                        hexSinceY2Mm_ = 0.0f;
                    }
                }
            }
            if (nowUs - branchCommitStartedAt_ < LINE_HEX_COMMIT_MAX_US) {
                float chosenPos = branchCommitSide_ > 0 ? line.rightClusterPos : line.leftClusterPos;
                if (std::abs(chosenPos) < 1.5f) {
                    chosenPos = static_cast<float>(branchCommitSide_) * 1.5f;
                }
                line.reading = LineReading::Position;
                line.position = chosenPos;
                line.confidence = std::max(line.confidence, 0.85f);
                line.signal = true;
                line.outer = std::abs(chosenPos) >= 1.4f;
                line.sharpCorner = false;
                direction_ = INVERT_PID_ERROR ? -branchCommitSide_ : branchCommitSide_;
            }
        }
    }

    if (digital && interrupted_ && cornerLatchDirection_ != 0 &&
        (nowUs - cornerLatchAt_ <= 240000u) &&
        line.reading == LineReading::Position && line.blackCount == 1 && line.outer) {
        const float errPos = INVERT_PID_ERROR ? -line.position : line.position;
        if (sign(errPos) == -cornerLatchDirection_) {
            line.reading = LineReading::Missing;
            line.black = {};
            line.blackCount = 0;
            line.clusterCount = 0;
            line.signal = false;
            line.outer = false;
            line.sharpCorner = false;
        }
    }
    if (line.reading == LineReading::Position) {
        mapValidSamples_ = std::min(mapValidSamples_ + 1, LINE_REACQUIRE_SAMPLES);
        if (mapValidSamples_ == LINE_REACQUIRE_SAMPLES) mapBlindUs_ = 0;
    } else {
        mapValidSamples_ = 0;
        mapBlindUs_ = std::min(mapBlindUs_ + dtUs, LINE_MAP_BRIDGE_US + 1);
    }
    if (line.reading != LineReading::Position) {
        if (!(digital && (line.blackCount >= ALL_BLACK_COUNT || line.reading == LineReading::Ambiguous) &&
              pendingBranchDir_ != 0 &&
              (nowUs - pendingBranchAt_ <= LINE_BRANCH_CORNER_WINDOW_US))) {
            pendingBranchDir_ = 0;
            pendingCenterClearUs_ = 0;
        }
        // Symmetric split with no usable side. Continue briefly on the
        // previous heading, without resetting the ambiguity deadline.
        const bool symmetricSplit = (line.blackCount == 2 && line.black[1] && line.black[3]) ||
                                    (line.blackCount == 3 && line.black[0] && line.black[2] && line.black[4]);
        if (digital && !interrupted_ && !invertedZoneActive_ && !hexModeActive_ &&
            !inFinishApproach && !cornerLatchDirection_ && !pendingBranchDir_ &&
            line.reading == LineReading::Ambiguous && symmetricSplit && hasValidHistory_ &&
            !lastOuter_ && std::abs(lastError_) <= 0.6f) {
            if (!ambiguity_) ambiguityAt_ = nowUs;
            ambiguity_ = true;
            if (nowUs - ambiguityAt_ < LINE_AMBIGUITY_LIMIT_US)
                return driveFinishStraight(output, false);
        }
        const bool latchedCorner = cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ <= 150000u);
        const bool allowAllBlack = latchedCorner && line.blackCount >= ALL_BLACK_COUNT;
        const bool borderEligible = invertedZoneActive_ ||
                                    (launchedFromBox_ ? (courseStage_ < 3)
                                                      : (runTimeUs_ >= LINE_HEX_ENABLE_MIN_RUN_US &&
                                                         runTimeUs_ < LINE_FINISH_MARKER_MIN_RUN_US));
        const bool inDaoEntryBorder = launchedFromBox_ && !invertedZoneDone_ && !invertedZoneActive_ &&
                                      !hexModeActive_ && !hexExitTaken_ && !pastDashes_ && courseStage_ == 0 &&
                                      runTimeUs_ > 800000u && runTimeUs_ < 30000000u &&
                                      line.blackCount >= ALL_BLACK_COUNT;
        const unsigned borderLimit = inDaoEntryBorder ? 160000u : LINE_FINISH_BORDER_HOLD_US;
        const bool inInvertedBorder = digital && !interrupted_ && !allowAllBlack &&
                                      line.reading == LineReading::Ambiguous &&
                                      line.blackCount >= ALL_BLACK_COUNT &&
                                      (borderEligible || forkApproach_) &&
                                      invertedBorderUs_ < borderLimit;
        if (inInvertedBorder) {
            invertedBorderUs_ += dtUs;
            ambiguity_ = false;
            straightUs_ = 0;
            finishMarkerUs_ = 0;
            if (!invertedZoneActive_ && (!hexModeActive_ || (launchedFromBox_ && runTimeUs_ < 3200000u))) {
                const float borderCap = std::min(static_cast<float>(settings.speed), 92.0f);
                if (borderCap < base_) base_ = borderCap;
            }
            return driveFinishStraight(output, false, false);
        }
        if (line.reading == LineReading::Ambiguous && line.blackCount >= ALL_BLACK_COUNT && !allowAllBlack &&
            (!launchedFromBox_ || courseStage_ == 3) &&
            runTimeUs_ >= LINE_FINISH_MARKER_MIN_RUN_US && effectiveTravel_ >= LINE_FINISH_MARKER_MIN_TRAVEL) {
            finishBoxProbing_ = false;
            finishBoxTravelMm_ = 0.0f;
            straightUs_ = 0;
            finishMarkerUs_ += dtUs;
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Ambiguous;
            if (finishMarkerUs_ >= LINE_FINISH_MARKER_US) output.fault = "FINISH_MARKER";
            return output;
        }
        finishMarkerUs_ = 0;
        const bool cornerAmbiguous = line.reading == LineReading::Ambiguous && digital && !interrupted_ &&
                                     !branchCommitActive_ &&
                                     direction_ != 0 && digitalEdgeDirection_ == direction_ &&
                                     (nowUs - digitalEdgeAt_ <= 200000u) &&
                                     (line.blackCount < ALL_BLACK_COUNT || allowAllBlack);
        if (cornerAmbiguous) {
            finishBoxProbing_ = false;
            finishBoxTravelMm_ = 0.0f;
            straightUs_ = 0;
            if (!ambiguity_) ambiguityAt_ = nowUs;
            ambiguity_ = true;
            const unsigned cornerAmbigLimit = allowAllBlack ? LINE_AMBIGUITY_LIMIT_US : LINE_AMBIGUITY_LIMIT_US * 2;
            if (nowUs - ambiguityAt_ < cornerAmbigLimit) {
                output.state = FollowState::Tracking;
                curveLevel_ = 1.0f;
                base_ = std::min(settings.speed * 0.24f, 26.0f);
                output.base = base_;
                output.error = static_cast<float>(direction_) * 2.0f;
                const float shapedError = shapeDigitalError(output.error);
                const int reverse = direction_ > 0 ? 0 : std::min(MAX_SPEED, LINE_REVERSE_PWM_LIMIT);
                const float bound = std::min(steeringLimit(wheelCeiling(settings), reverse),
                                             direction_ > 0 ? 78.0f : static_cast<float>(MAX_SPEED));
                pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(shapedError, 0.0f, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, reverse, nowUs, settings), false);
            }
        }
        const bool bumpFinishReady = bumpFinishArmed_ &&
                                     (nowUs - bumpFinishArmedAt_ <= LINE_BUMP_FINISH_HOLD_US) &&
                                     !lastSharpCorner_;
        const bool finishApproachReady = barApproach || (inFinishApproach && !lastOuter_ &&
                                         (!launchedFromBox_ || speedBumpBars_ >= 1 || noEdgeUs_ >= LINE_FINISH_BOX_APPROACH_US));
        const bool finishBoxEligible = (!SENSOR5_DISABLED_4EYE_HOTFIX || barApproach) &&
                                       line.reading == LineReading::Missing && digital && !interrupted_ &&
                                       (bumpFinishReady || finishApproachReady ||
                                        (!pastDashes_ && courseStage_ == 3 && hasValidHistory_ && !lastOuter_ &&
                                         std::abs(lastError_) <= 1.05f &&
                                         runTimeUs_ >= LINE_FINISH_BOX_MIN_RUN_US &&
                                         effectiveTravel_ >= LINE_FINISH_BOX_MIN_TRAVEL &&
                                         noEdgeUs_ >= LINE_FINISH_BOX_APPROACH_US));
        if (line.reading == LineReading::Missing && digital && !interrupted_ &&
            (finishBoxProbing_ || finishBoxEligible)) {
            if (!finishBoxProbing_) {
                finishBoxProbing_ = true;
                finishBoxStartedAt_ = nowUs;
                finishBoxTravelMm_ = 0.0f;
            }
            finishBoxTravelMm_ += std::max(0.0f, routeSpeedMmS_) * dt;
            finishBorderUs_ = 0;
            inSpeedBumpBar_ = false;
            ambiguity_ = false;
            straightUs_ = 0;
            gapBridging_ = false;
            curvedGapActive_ = false;
            const unsigned blankUs = nowUs - finishBoxStartedAt_;
            if (blankUs >= LINE_FINISH_BOX_BLANK_US) {
                base_ = 0;
                motorSigns_ = {};
                output.state = FollowState::Tracking;
                output.fault = "FINISH_BOX";
                return output;
            }
            return driveFinishStraight(output, blankUs >= LINE_FINISH_BOX_BLANK_US - LINE_FINISH_BOX_DECEL_US);
        }
        finishBoxProbing_ = false;
        finishBoxTravelMm_ = 0.0f;
        // A plain gap after a centred stripe, including the finish approach.
        // Keep a latched corner, a fork or the curved dashed arc in its own handler.
        if (digital && line.reading == LineReading::Missing && hasValidHistory_ &&
            !interrupted_ && !lastOuter_ && !lastSharpCorner_ && !invertedZoneActive_ &&
            !hexModeActive_ && !cornerLatchDirection_ && !pendingBranchDir_ &&
            !curvedGapEligible_ && !curvedGapActive_ && (pastDashes_ || dashCount_ < 2) &&
            std::abs(lastError_) <= 0.6f) {
            gapBridging_ = true;
            gapStartedAt_ = nowUs - continuousBlankUs_ + dtUs;
            derivativeReady_ = false;
            return driveFinishStraight(output, false);
        }
        // Curved "Mat line" open-loop curvature hold takes precedence over legacy hrc::route bridging.
        const bool inDashArc = dashCount_ >= 2 && nowUs - lastDashAt_ < 320000u;
        if (line.reading == LineReading::Missing && digital && !interrupted_ &&
            hasValidHistory_ && launchedFromBox_ && !pastDashes_ &&
            ((curvedGapEligible_ && !lastSharpCorner_ && (!lastOuter_ || curveLevel_ >= 0.35f)) ||
             inDashArc)) {
            if (!gapBridging_) {
                gapBridging_ = true;
                gapStartedAt_ = nowUs;
            }
            const unsigned curveGapLimit = inDashArc ? 300000u : LINE_CURVE_GAP_BRIDGE_US;
            if (nowUs - gapStartedAt_ < curveGapLimit) {
                curvedGapActive_ = true;
                hasCurvedGap_ = true;
                lastCurvedGapAt_ = nowUs;
                ambiguity_ = false;
                straightUs_ = 0;
                output.state = FollowState::Tracking;
                const float rawVirtual = (std::abs(lastError_) >= 0.35f) ? lastError_ : curveError_;
                const float virtualError = std::clamp(rawVirtual, -1.2f, 1.2f);
                derivative_ -= dt / (LINE_DERIVATIVE_TAU_S + dt) * derivative_;
                curveLevel_ = std::max(curveLevel_, std::min(1.0f, std::abs(virtualError) / 1.8f));
                const float target = std::min(static_cast<float>(settings.speed),
                                              std::clamp(settings.speed * 0.72f, 95.0f, 115.0f));
                base_ = std::clamp(target, std::max(0.0f, base_ - 1500.0f * dt), base_ + 400.0f * dt);
                output.base = base_;
                output.error = virtualError;
                const float shapedError = shapeDigitalError(virtualError);
                const float bound = steeringLimit(wheelCeiling(settings), 0);
                pid_.configure({settings.kp, settings.ki, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(shapedError, derivative_, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, 0, nowUs, settings), false);
            }
        }
        // Use the START-anchored outer route during a short optical dropout on initial straight only.
        if (digital && launchedFromBox_ && hasValidHistory_ && !interrupted_ &&
            line.reading == LineReading::Missing && !lastOuter_ &&
            !curvedGapEligible_ && std::abs(curveError_) < 0.15f &&
            courseStage_ == 0 && routeSegment_ == 0 &&
            routeSegment_ < hrc::segmentCount && hrc::route[routeSegment_].lengthMm > 0 &&
            (hrc::route[routeSegment_].turnRad == 0 ? std::abs(lastError_) < 0.5f :
             sign(lastError_) == sign(hrc::route[routeSegment_].turnRad)) &&
            mapBlindUs_ <= LINE_MAP_BRIDGE_US) {
            if (!gapBridging_) {
                gapBridging_ = true;
                gapStartedAt_ = nowUs;
            }
            ambiguity_ = false;
            straightUs_ = 0;
            derivativeReady_ = false;
            pid_.reset();
            const auto& segment = hrc::route[routeSegment_];
            const float pace = std::min(settings.speed, LINE_FINISH_BOX_PARK_PWM);
            base_ = pace;
            output.base = base_;
            const float steering = pace * hrc::wheelTrackMm * segment.turnRad / (2 * segment.lengthMm) + settings.trim;
            return drive(output, steering, 0, nowUs, settings);
        }
        if (line.reading == LineReading::Missing && digital && !interrupted_ &&
            hasValidHistory_ && !lastOuter_ &&
            (direction_ != 0 || straightUs_ >= LINE_STRAIGHT_BOOST_DELAY_US) &&
            (std::abs(lastError_) < 0.5f || sign(lastError_) == direction_)) {
            if (!gapBridging_) {
                gapBridging_ = true;
                gapStartedAt_ = nowUs;
            }
            const bool fromCenter = std::abs(lastError_) < 0.5f;
            if (!fromCenter) straightUs_ = 0;
            const float highSpeedFrac = unit((base_ - 105.0f) / 40.0f);
            const unsigned centerLimit = static_cast<unsigned>(
                LINE_DO_CENTER_GAP_BRIDGE_US - highSpeedFrac * (LINE_DO_CENTER_GAP_BRIDGE_US - 35000u));
            const unsigned bridgeLimit = fromCenter ? centerLimit : LINE_DO_GAP_BRIDGE_US;
            if (nowUs - gapStartedAt_ < bridgeLimit) {
                ambiguity_ = false;
                output.state = FollowState::Tracking;
                const unsigned gapElapsed = nowUs - gapStartedAt_;
                float virtualError = fromCenter ? (gapElapsed >= 10000u ? static_cast<float>(direction_) * 0.40f : 0.0f)
                                                : lastError_;
                if (!fromCenter && sign(derivative_) == sign(lastError_)) {
                    virtualError = std::clamp(virtualError + sign(lastError_) * 0.35f, -1.6f, 1.6f);
                }
                derivative_ -= dt / (LINE_DERIVATIVE_TAU_S + dt) * derivative_;
                curveLevel_ = std::max(curveLevel_, std::min(1.0f, std::abs(virtualError) / 1.8f));
                const float target = fromCenter ? std::min(settings.speed * 0.82f, 125.0f)
                                                : std::min(settings.speed * 0.48f, 48.0f);
                const float maxDrop = fromCenter ? 2000.0f * dt : 4500.0f * dt;
                base_ = std::clamp(target, std::max(0.0f, base_ - maxDrop), base_ + 200.0f * dt);
                output.base = base_;
                output.error = virtualError;
                const float shapedError = shapeDigitalError(virtualError);
                const float bound = steeringLimit(wheelCeiling(settings), 0);
                pid_.configure({settings.kp, settings.ki, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(shapedError, derivative_, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, 0, nowUs, settings), false);
            }
        }
        straightUs_ = 0;
        curvedGapActive_ = false;
        curvedGapEligible_ = false;
        curvedHoldUs_ = 0;
        inSpeedBumpBar_ = false;
        if (courseStage_ == 3 && speedBumpBars_ == 0 && !finishBoxProbing_) {
            finishApproachArmed_ = false;
            finishApproachLatched_ = false;
            noEdgeUs_ = 0;
        }
        if (!interrupted_) {
            interrupted_ = true;
            interruptedAt_ = gapBridging_ ? gapStartedAt_ : nowUs;
        }
        // Two consistent sightings can straddle one dropped digital sample.
        // Coast on that sample instead of issuing another search pivot.
        if (digital && line.reading == LineReading::Missing && reacquireSamples_ >= 2 &&
            !reacquireSkippedBlank_ && dtUs <= 2 * LINE_PERIOD_US &&
            nowUs - interruptedAt_ < LINE_LOSS_LIMIT_US) {
            reacquireSkippedBlank_ = true;
            derivativeReady_ = false;
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Recover;
            return output;
        }
        reacquireSkippedBlank_ = false;
        gapBridging_ = false;
        derivativeReady_ = false;
        pid_.reset();
        settling_ = false;
        reacquireSamples_ = 0;
        directionCandidate_ = 0;
        reverseAtEdge_ = false;
        const unsigned unavailableUs = nowUs - interruptedAt_;
        if (line.reading == LineReading::Ambiguous) {
            if (line.blackCount >= ALL_BLACK_COUNT) cornerLatchDirection_ = 0;
            if (!ambiguity_) ambiguityAt_ = nowUs;
            ambiguity_ = true;
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Ambiguous;
            if (nowUs - ambiguityAt_ >= LINE_AMBIGUITY_LIMIT_US || unavailableUs >= LINE_LOSS_LIMIT_US)
                output.fault = "LINE_AMBIGUOUS";
            return output;
        }
        ambiguity_ = false;
        curveLevel_ = 1.0f;
        output.state = FollowState::Search;
        if (unavailableUs >= LINE_LOSS_LIMIT_US) { output.fault = "LINE_LOST_TIMEOUT"; return output; }
        base_ = 0;
        if (direction_ == 0) { motorSigns_ = {}; return output; }
        const bool recentDigitalEdge = digital && digitalEdgeDirection_ == direction_ &&
                                       interruptedAt_ - digitalEdgeAt_ <= 250000u;
        const unsigned primarySearchUs = recentDigitalEdge ? LINE_DO_EDGE_SEARCH_US : LINE_PRIMARY_SEARCH_US;
        const int direction = unavailableUs < primarySearchUs ? direction_ : -direction_;
        const int baseSharpLimit = SENSOR5_DISABLED_4EYE_HOTFIX && direction < 0
                                       ? std::min(LINE_SEARCH_PWM_LIMIT, settings.pivotSpeed + 45)
                                       : std::min(settings.pivotSpeed, LINE_SEARCH_PWM_LIMIT);
        const int searchLimit = recentDigitalEdge && lastSharpCorner_
                                    ? baseSharpLimit
                                    : LINE_SEARCH_PWM_LIMIT;
        int effort = std::min(settings.speed, searchLimit);
        if (direction < 0) {
            if (settings.start[2] > 0) {
                effort = std::min(searchLimit,
                                  std::max(effort, settings.start[2] + (recentDigitalEdge ? 85 : 65)));
            } else if (recentDigitalEdge) {
                effort = std::min(searchLimit, std::max(effort, settings.speed + 30));
            }
            output.correction = static_cast<float>(direction * effort);
            // Search to the left by advancing the outside wheel.
            motorSigns_[0] = 0;
            output.right = std::min(wheelDuty(effort, 1, nowUs, settings), searchLimit);
            if (output.right > LINE_LEFT_INNER_PWM) output.left = LINE_LEFT_INNER_PWM;
            else output.right = 0;
            return finishStep(output, false);
        }
        // On the dashed arc, arc forward-right instead of reverse-pivoting onto the inner R231 circle.
        if (launchedFromBox_ && !pastDashes_ && dashCount_ >= 2 && nowUs - lastDashAt_ < 500000u) {
            const int leftDuty = std::min(125, settings.speed);
            const int rightDuty = std::min(70, settings.speed);
            output.left = wheelDuty(leftDuty, 0, nowUs, settings);
            output.right = wheelDuty(rightDuty, 1, nowUs, settings);
            return finishStep(output, false);
        }
        // A rightward search can pivot with the right wheel in reverse.
        int leftEffort = effort;
        const int reverseLimit = std::min(searchLimit, LINE_REVERSE_PWM_LIMIT);
        int revEffort = std::min(effort, reverseLimit);
        if (settings.start[0] > 0) {
            leftEffort = std::min(searchLimit,
                                  std::max(std::min(effort, 125),
                                           settings.start[0] + (recentDigitalEdge ? 40 : 25)));
            revEffort = std::min(reverseLimit,
                                 settings.start[3] + (recentDigitalEdge ? 30 : 20));
        } else if (recentDigitalEdge) {
            leftEffort = std::min(searchLimit, std::max(effort, settings.speed + 25));
            revEffort = std::min(leftEffort, reverseLimit);
        }
        output.correction = static_cast<float>(direction * leftEffort);
        output.left = std::clamp(wheelDuty(leftEffort, 0, nowUs, settings), 0, searchLimit);
        output.right = std::clamp(wheelDuty(-revEffort, 1, nowUs, settings), -reverseLimit, 0);
        if (output.left == 0 || output.right == 0) output.left = output.right = 0;
        return finishStep(output, false);
    }

    finishBorderUs_ = 0;
    inSpeedBumpBar_ = false;
    gapBridging_ = false;
    curvedGapActive_ = false;
    ambiguity_ = false;
    finishBoxProbing_ = false;
    finishBoxTravelMm_ = 0.0f;
    finishMarkerUs_ = 0;
    hasValidHistory_ = true;
    output.error = INVERT_PID_ERROR ? -line.position : line.position;
    const float magnitude = std::abs(output.error);
    if (line.outer || line.sharpCorner) {
        noEdgeUs_ = 0;
    } else if (!interrupted_ && magnitude <= 1.1f) {
        noEdgeUs_ = std::min(noEdgeUs_ + dtUs, 5000000u);
    }
    if (digital && !interrupted_ && courseStage_ == 3 &&
        runTimeUs_ >= LINE_FINISH_BOX_MIN_RUN_US &&
        effectiveTravel_ >= LINE_FINISH_BOX_MIN_TRAVEL &&
        !line.outer && !line.sharpCorner && magnitude <= 1.05f &&
        (noEdgeUs_ >= LINE_FINISH_BOX_APPROACH_US ||
         (finishApproachArmed_ && finishApproachLatched_ &&
          (nowUs - finishApproachLatchAt_ <= LINE_FINISH_APPROACH_LATCH_US)))) {
        finishApproachArmed_ = true;
        finishApproachAt_ = nowUs;
    }
    const auto finishPosition = [&](FollowOutput result) {
        return finishStep(result, true);
    };
    if (digital && !interrupted_ && cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ <= 200000u)) {
        if (!line.sharpCorner) {
            cornerLatchDirection_ = 0;
        } else if (line.sharpCorner && sign(output.error) == -cornerLatchDirection_ && magnitude >= 1.4f) {
            straightUs_ = 0;
            pendingBranchDir_ = 0;
            output.state = FollowState::Tracking;
            curveLevel_ = 1.0f;
            base_ = std::min(settings.speed * 0.24f, 26.0f);
            output.base = base_;
            output.error = static_cast<float>(cornerLatchDirection_) * 2.0f;
            direction_ = cornerLatchDirection_;
            digitalEdgeDirection_ = cornerLatchDirection_;
            digitalEdgeAt_ = nowUs;
            lastOuter_ = true;
            lastSharpCorner_ = true;
            ambiguity_ = false;
            const float shapedError = shapeDigitalError(output.error);
            const int reverse = cornerLatchDirection_ > 0 ? 0 : std::min(MAX_SPEED, LINE_REVERSE_PWM_LIMIT);
            const float bound = std::min(steeringLimit(wheelCeiling(settings), reverse),
                                         cornerLatchDirection_ > 0 ? 78.0f : static_cast<float>(MAX_SPEED));
            pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
            const auto pid = pid_.updateWithRate(shapedError, 0.0f, dt, 0.0f);
            if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
            output.p = pid.p;
            output.i = pid.i;
            output.d = pid.d;
            return finishPosition(drive(output, pid.output, reverse, nowUs, settings));
        }
    }
    const bool digitalEdge = digital && (line.outer || line.sharpCorner) && magnitude >= DIGITAL_SHARP_EDGE_POSITION;
    lastOuter_ = line.outer || line.sharpCorner;
    lastSharpCorner_ = line.sharpCorner;
    if (interrupted_) {
        if (nowUs - interruptedAt_ >= LINE_LOSS_LIMIT_US) {
            output.fault = "LINE_LOST_TIMEOUT";
            return output;
        }
        if (digital && reacquireSamples_ != 0 &&
            std::abs(line.position - reacquirePosition_) > DIGITAL_REACQUIRE_MAX_STEP) {
            reacquireSamples_ = 0;
            reacquireSkippedBlank_ = false;
        }
        reacquirePosition_ = line.position;
        if (++reacquireSamples_ >= LINE_REACQUIRE_SAMPLES) {
            interrupted_ = false;
            settling_ = true;
            settledAt_ = nowUs;
            reacquireSamples_ = 0;
            reacquireSkippedBlank_ = false;
        }
    }
    if (settling_ && nowUs - settledAt_ >= LINE_SETTLE_US) settling_ = false;
    output.state = interrupted_ || settling_ ? FollowState::Recover : FollowState::Tracking;
    if (!derivativeReady_) derivative_ = 0;
    else {
        const float instantaneous = std::clamp((output.error - lastError_) / dt, -35.0f, 35.0f);
        derivative_ += dt / (LINE_DERIVATIVE_TAU_S + dt) * (instantaneous - derivative_);
    }
    lastError_ = output.error;
    derivativeReady_ = true;
    if (digital && line.sharpCorner) {
        derivative_ = 0.0f;
        derivativeReady_ = false;
    }
    const int side = magnitude >= 0.30f && line.confidence >= 0.35f ? sign(output.error) : 0;
    const bool keepRecentEdgeDir = digital && !digitalEdge && digitalEdgeDirection_ != 0 &&
                                   (nowUs - digitalEdgeAt_ <= 100000u) && side == -digitalEdgeDirection_;
    if (!interrupted_ && side != 0 && !keepRecentEdgeDir && (digital || side == directionCandidate_ || digitalEdge)) {
        direction_ = side;
        if (digitalEdge) {
            digitalEdgeDirection_ = side;
            digitalEdgeAt_ = nowUs;
        }
        if (digital && line.sharpCorner) {
            cornerLatchDirection_ = side;
            cornerLatchAt_ = nowUs;
        }
    }
    directionCandidate_ = side;
    const float instCurve = line.sharpCorner ? 1.0f :
                            (line.outer || magnitude >= 1.4f) ? 0.90f :
                            magnitude >= 0.9f ? 0.50f :
                            magnitude >= 0.4f ? 0.25f : 0.0f;
    if (hexModeActive_ && (line.outer || line.sharpCorner || magnitude >= 0.9f)) {
        hexModeAt_ = nowUs;
    }
    if (line.sharpCorner || line.outer) {
        curveLevel_ = std::max(curveLevel_, instCurve);
    } else if (instCurve > curveLevel_) {
        curveLevel_ = std::min(1.0f, curveLevel_ + (instCurve - curveLevel_) * std::min(1.0f, dt / 0.025f));
    } else if (magnitude <= 0.25f) {
        curveLevel_ = std::max(0.0f, curveLevel_ - dt / 0.32f);
    }
    if (!line.sharpCorner && !interrupted_) {
        constexpr float curveTauS = 0.08f;
        curveError_ += (dt / (curveTauS + dt)) * (output.error - curveError_);
        if (curveLevel_ >= 0.25f && std::abs(curveError_) >= 0.15f) {
            curvedHoldUs_ = std::min(curvedHoldUs_ + dtUs, 500000u);
            if (curvedHoldUs_ >= LINE_CURVE_GAP_ARM_US) curvedGapEligible_ = true;
        } else {
            const unsigned decay = 2 * dtUs;
            curvedHoldUs_ = curvedHoldUs_ > decay ? curvedHoldUs_ - decay : 0;
            if (curvedHoldUs_ == 0 || (curveLevel_ < 0.20f && std::abs(curveError_) < 0.12f)) {
                curvedGapEligible_ = false;
            }
        }
    }
    // At cruising duty the digital array can move from center to an edge in two steps.
    // Anticipate outward motion for braking only, leaving PID on the measured position.
    const float cruiseFraction = digital ? unit((base_ - 100.0f) / 50.0f) : 0.0f;
    const float outwardRate = std::max(0.0f, sign(output.error) * derivative_);
    const float lookahead = cruiseFraction * std::min(0.5f, outwardRate * LINE_DERIVATIVE_TAU_S);
    const float risk = std::max({unit((magnitude + lookahead) / 1.9f), unit(std::abs(derivative_) / 22.0f) * 0.75f,
                                 unit((0.68f - line.confidence) / 0.50f), line.outer ? 0.65f : 0.0f,
                                 digital ? curveLevel_ * 0.55f : 0.0f});
    if (digital && output.state == FollowState::Tracking && magnitude <= 0.15f && line.blackCount <= 2 &&
        !line.outer && !line.sharpCorner && curveLevel_ < 0.20f) {
        straightUs_ = std::min(straightUs_ + dtUs, 5000000u);
    } else {
        straightUs_ = 0;
    }
    const bool fastDrift = digital && base_ > 80.0f && magnitude >= 1.35f &&
                           sign(derivative_) == sign(output.error) && std::abs(derivative_) >= 9.0f;
    float target = settings.speed * (1.0f - (digital ? 0.60f : 0.62f) * risk);
    if (digital && straightUs_ >= LINE_STRAIGHT_BOOST_DELAY_US && magnitude <= 0.15f && risk < 0.25f) {
        const int boost = std::min(LINE_STRAIGHT_BOOST_PWM, std::max(20, settings.speed - 100));
        const float boostCap = static_cast<float>(std::min(MAX_SPEED - 10, settings.speed + boost));
        const float boostElapsedS = (straightUs_ - LINE_STRAIGHT_BOOST_DELAY_US) * 0.000001f;
        const float straightTarget = std::min(boostCap, static_cast<float>(settings.speed) + LINE_STRAIGHT_BOOST_RATE * boostElapsedS);
        target = std::max(target, straightTarget * (1.0f - 0.5f * risk));
    }
    if (digital) {
        if (forkApproach_) target = std::min(target, static_cast<float>(LINE_CORNER_PROBE_PWM));
        if (line.sharpCorner) target = std::min(target, std::min(settings.speed * 0.24f, 26.0f));
        else if (line.outer || magnitude >= 1.4f) target = std::min(target, std::min(settings.speed * 0.38f, 36.0f));
        else if (fastDrift) target = std::min(target, std::min(settings.speed * 0.52f, 56.0f));
        else if (magnitude >= 0.9f) {
            target = std::min(target, std::min(settings.speed * 0.72f, 118.0f));
            if (!interrupted_ && output.error > 0.0f && magnitude <= 1.1f && std::abs(derivative_) < 8.0f) {
                target = std::max(target, std::min(settings.speed * 0.80f, 132.0f));
            }
        }
    }
    if (hexModeActive_) target = std::min(target, hexYCount_ >= 2 ? 88.0f : 108.0f);
    if (pastDashes_) target = std::min(target, 130.0f);
    if (output.state == FollowState::Recover) {
        target = std::min(target, std::min(settings.speed * 0.64f, 108.0f));
    }
    if (digital && interrupted_) {
        if (magnitude <= 1.2f || sign(output.error) == direction_) {
            base_ = 0;
            output.base = 0;
            motorSigns_ = {};
            return finishPosition(output);
        }
        base_ = 0;
        output.base = 0;
        const float steer = std::clamp(settings.kp * output.error, -60.0f, 60.0f);
        return finishPosition(drive(output, steer, 0, nowUs, settings));
    }
    if (interrupted_) target = 0; // Proportional steering on the first candidate, forward only after confirmation.
    const bool leavingBoost = base_ > settings.speed && straightUs_ == 0;
    if (digital && (leavingBoost || forkApproach_ || line.outer || line.sharpCorner || magnitude >= 1.4f) && target < base_) {
        base_ = target;
    } else {
        const float maxDrop = fastDrift ? 18000.0f * dt :
                              ((digital && magnitude >= 0.9f) ? 14000.0f * dt : (4000.0f + 20000.0f * lookahead) * dt);
        const float maxRise = (base_ < 1.0f) ? 2400.0f * dt
                                             : ((digital && curveLevel_ > 0.2f) ? 420.0f * dt : 1100.0f * dt);
        base_ = std::clamp(target, std::max(0.0f, base_ - maxDrop), base_ + maxRise);
    }
    output.base = base_;
    const float trim = (interrupted_ || base_ < 20.0f || (digital && magnitude >= 1.4f)) ? 0.0f :
                       std::clamp(static_cast<float>(settings.trim), -base_ * 0.25f, base_ * 0.25f);
    const float ki = output.state == FollowState::Tracking ? settings.ki : 0.0f;
    if (digital && output.state == FollowState::Tracking && magnitude < 0.25f) {
        pid_.decayIntegral(std::max(0.0f, 1.0f - dt / 0.12f));
    }
    const float shapedError = digital ? shapeDigitalError(output.error) : output.error;
    const float demand = settings.kp * shapedError + ki * pid_.integral() + settings.kd * derivative_ + trim;
    const float edgeEnter = digital ? DIGITAL_SHARP_EDGE_POSITION : LINE_EDGE_REVERSE_ENTER;
    reverseAtEdge_ = ((line.outer || line.sharpCorner) && sign(demand) == sign(output.error) &&
                      magnitude >= (reverseAtEdge_ ? LINE_EDGE_REVERSE_EXIT : edgeEnter)) || fastDrift;
    const bool rightSharpCorner = digital && !interrupted_ && line.sharpCorner && output.error > 0.0f;
    const int reverse = (interrupted_ || (!rightSharpCorner && reverseAtEdge_)) ? std::min(MAX_SPEED, LINE_REVERSE_PWM_LIMIT) : 0;
    const float bound = steeringLimit(wheelCeiling(settings), reverse);
    // While reacquiring, cap steering at the reverse limit so there is no forward demand.
    const float pidLimit = interrupted_ ? std::min(bound, static_cast<float>(reverse))
                                        : (rightSharpCorner ? std::min(bound, 78.0f) : bound);
    pid_.configure({settings.kp, ki, settings.kd, PID_INTEGRAL_LIMIT, pidLimit});
    const auto pid = pid_.updateWithRate(shapedError, derivative_, dt, trim);
    if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
    output.p = pid.p;
    output.i = pid.i;
    output.d = pid.d;
    return finishPosition(drive(output, pid.output, reverse, nowUs, settings));
}
