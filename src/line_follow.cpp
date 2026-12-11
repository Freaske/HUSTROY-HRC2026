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
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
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

    if (mode == SensorInputMode::DIGITAL_DO) {
        for (const auto& rule : DIGITAL_CORNER_RULES) {
            if (frame.active == rule.pattern) {
                line.reading = LineReading::Position;
                line.position = cal.coordinates[rule.edgeIndex] * rule.scale;
                line.confidence = rule.confidence;
                line.signal = true;
                line.outer = true;
                line.sharpCorner = true;
                return line;
            }
        }
    }

    unsigned clusters = 0;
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
            line.position = moment / total;
            line.confidence = std::max(line.confidence, unit(0.75f * peak + 0.25f * total));
            line.outer = line.outer || (first == 0 && weights.front() >= LINE_MIN_MASS) ||
                         (end == SENSOR_COUNT && weights.back() >= LINE_MIN_MASS);
        }
        first = end;
    }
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
                                     unsigned dtUs) {
    if (output.fault || finishBoxProbing_) return;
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
        if (output.right <= 0 && diff >= 110) {
            finalTurnUs_ = std::min(finalTurnUs_ + dtUs, 1000000u);
        } else if (diff <= -40) {
            finalTurnUs_ = 0;
        }
        if (finalTurnUs_ >= LINE_FINISH_FINAL_TURN_US) {
            courseStage_ = 3;
            // The observed final right turn anchors the last straight independently
            // of wheel slip accumulated since START.
            if (launchedFromBox_) {
                routeSegment_ = hrc::segmentCount - 1;
                routeOffsetMm_ = 0;
            }
            noEdgeUs_ = 0;
        }
    }
}

FollowOutput LineFollower::drive(FollowOutput output, float steering, int reverseLimit,
                                 unsigned nowUs, const TuningParameters& settings) {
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
        const bool cutLeft = leftReq <= 0.0f ||
                             (hasDeadBand && turn >= 36.0f && leftReq < settings.sustain[0] * 0.72f);
        if (cutLeft) {
            if (hasDeadBand && turn >= 36.0f) {
                rightReq = std::min(ceiling, std::max(rightReq, static_cast<float>(settings.sustain[2]) + turn * 0.95f));
            }
            output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), 0, MAX_SPEED);
            if (reverseLimit > 0 && leftReq < -4.0f) {
                output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), -reverseLimit, MAX_SPEED);
            } else {
                motorSigns_[0] = 0;
                output.left = 0;
            }
            return output;
        }
        output.right = std::clamp(wheelDuty(rightReq, 1, nowUs, settings), 0, MAX_SPEED);
        output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), -reverseLimit, MAX_SPEED);
        if (output.right <= 0) {
            output.left = 0;
            motorSigns_[0] = 0;
        } else if (hasDeadBand && output.left > 0) {
            const float desiredDiff = std::max(2.0f, rightReq - leftReq);
            const int desiredOutside = output.left + static_cast<int>(std::lround(desiredDiff));
            output.right = std::min(maxCeilingPwm, std::max(output.right, desiredOutside));
            if (output.left >= output.right - static_cast<int>(std::lround(desiredDiff * 0.35f))) {
                const int capped = std::max(0, output.right - static_cast<int>(std::lround(desiredDiff * 0.5f)));
                if (capped < settings.sustain[0]) {
                    motorSigns_[0] = 0;
                    output.left = 0;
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
    output.left = std::clamp(wheelDuty(leftReq, 0, nowUs, settings), -reverseLimit, MAX_SPEED);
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
    const auto out = control(line, settings, nowUs, dtUs);
    routeSpeedMmS_ = (out.left + out.right) * 0.5f * hrc::mmPerSecondPerPwm;
    routeTurnMmS_ = (out.left - out.right) * 0.5f * hrc::mmPerSecondPerPwm;
    return out;
}

FollowOutput LineFollower::control(const LineObservation& line, const TuningParameters& settings,
                                   unsigned nowUs, unsigned dtUs) {
    FollowOutput output;
    if (line.reading == LineReading::Invalid) { output.fault = "SENSOR_FAULT"; return output; }
    if (dtUs == 0 || dtUs >= LINE_STALE_US) { output.fault = "STALE_CONTROL"; return output; }
    const bool digital = SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO;
    const float dt = dtUs * 0.000001f;
    bumpSlowUs_ = bumpSlowUs_ > dtUs ? bumpSlowUs_ - dtUs : 0;
    output.bumpActive = bumpSlowUs_ > 0;
    bumpGraceUs_ = bumpGraceUs_ > dtUs ? bumpGraceUs_ - dtUs : 0;
    gearModeUs_ = gearModeUs_ > dtUs ? gearModeUs_ - dtUs : 0;
    output.gearActive = gearModeUs_ > 0;
    const int pivotRevLimit = std::min({MAX_SPEED, LINE_REVERSE_PWM_LIMIT, settings.pivotSpeed});
    const int pivotFwdLimit = std::min({MAX_SPEED, LINE_SEARCH_PWM_LIMIT, settings.pivotSpeed});
    if (startLaunching_) {
        if (line.reading == LineReading::Position && !line.sharpCorner && line.blackCount <= 2) {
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
            const float launchTrim = base_ < 20.0f ? 0.0f :
                                     std::clamp(static_cast<float>(settings.trim), -base_ * 0.25f, base_ * 0.25f);
            const float bound = steeringLimit(wheelCeiling(settings), 0);
            pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
            const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, launchTrim);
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
                : std::min(settings.speed * 0.80f, static_cast<float>(LINE_FINISH_BOX_PARK_PWM));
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
    const bool inFinishApproach = digital && !interrupted_ && finishApproachArmed_ &&
                                  (nowUs - finishApproachAt_ <= LINE_FINISH_APPROACH_HOLD_US);
    const bool inStartExitBorder = digital && !interrupted_ && launchedFromBox_ &&
                                   runTimeUs_ < 250000u;
    const bool holdThinBorder = (inStartExitBorder || inFinishApproach) &&
                                finishBorderUs_ < LINE_FINISH_BORDER_HOLD_US;
    if (finishBoxProbing_ && line.reading != LineReading::Missing) {
        if (line.blackCount >= 3 && nowUs - finishBoxStartedAt_ >= 220000u) {
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Tracking;
            output.fault = "FINISH_BOX";
            return output;
        }
        finishBoxProbing_ = false;
    }
    runTimeUs_ = std::min(runTimeUs_ + dtUs, 600000000u);
    const auto finishStep = [&](FollowOutput result, bool trackTravel) {
        if (trackTravel) recordTravel(result, dt, settings);
        updateCourseStage(line, result, dtUs);
        return result;
    };
    if (cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ > 200000u)) {
        cornerLatchDirection_ = 0;
    }
    if (line.reading == LineReading::Position) {
        mapValidSamples_ = std::min(mapValidSamples_ + 1, LINE_REACQUIRE_SAMPLES);
        if (mapValidSamples_ == LINE_REACQUIRE_SAMPLES) mapBlindUs_ = 0;
    } else {
        mapValidSamples_ = 0;
        mapBlindUs_ = std::min(mapBlindUs_ + dtUs, LINE_MAP_BRIDGE_US + 1);
    }
    if (line.reading != LineReading::Position) {
        pendingBranchDir_ = 0;
        const bool latchedCorner = cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ <= 150000u);
        const bool allowAllBlack = latchedCorner && line.blackCount == SENSOR_COUNT;
        if (line.reading == LineReading::Ambiguous && holdThinBorder) {
            bumpCrossUs_ = 0;
            finishBorderUs_ += dtUs;
            ambiguity_ = false;
            straightUs_ = 0;
            finishMarkerUs_ = 0;
            return driveFinishStraight(output, false, inStartExitBorder && !inFinishApproach);
        }
        const bool wideBumpPattern = line.blackCount == SENSOR_COUNT ||
                                     (line.black[0] && line.black[4] && line.blackCount >= 3);
        const bool eligibleBump = line.reading == LineReading::Ambiguous && digital && !interrupted_ &&
                                  wideBumpPattern &&
                                  (bumpSlowUs_ > 0 ||
                                   (bumpGraceUs_ > 0 && (line.blackCount == SENSOR_COUNT || cornerLatchDirection_ == 0)));
        if (eligibleBump) {
            cornerLatchDirection_ = 0;
            pendingBranchDir_ = 0;
            bumpCrossUs_ += dtUs;
            if (line.blackCount == SENSOR_COUNT && runTimeUs_ >= LINE_FINISH_MARKER_MIN_RUN_US &&
                effectiveTravel_ >= LINE_FINISH_MARKER_MIN_TRAVEL) {
                finishMarkerUs_ += dtUs;
            } else {
                finishMarkerUs_ = 0;
            }
            if (bumpCrossUs_ < LINE_BUMP_CROSS_US) {
                if (!inBumpPulse_ && (bumpCount_ == 0 || bumpClearUs_ >= 60000u)) {
                    ++bumpCount_;
                    inBumpPulse_ = true;
                    bumpClearUs_ = 0;
                }
                bumpSlowUs_ = LINE_BUMP_HOLD_US;
                output.bumpActive = true;
                ambiguity_ = false;
                straightUs_ = 0;
                finishBoxProbing_ = false;
                output.state = FollowState::Tracking;
                output.error = 0.0f;
                const float bumpTarget = std::min(static_cast<float>(settings.speed),
                                                  static_cast<float>(settings.bumpSpeed));
                base_ = std::clamp(bumpTarget, std::max(0.0f, base_ - 12000.0f * dt), base_ + 4000.0f * dt);
                output.base = base_;
                const float bumpTrim = base_ < 20.0f ? 0.0f :
                                       std::clamp(static_cast<float>(settings.trim), -base_ * 0.25f, base_ * 0.25f);
                const float bound = steeringLimit(wheelCeiling(settings), 0);
                pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, bumpTrim);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, 0, nowUs, settings), true);
            }
        } else {
            bumpCrossUs_ = 0;
        }
        if (line.reading == LineReading::Ambiguous && line.blackCount == SENSOR_COUNT && !allowAllBlack &&
            runTimeUs_ >= LINE_FINISH_MARKER_MIN_RUN_US && effectiveTravel_ >= LINE_FINISH_MARKER_MIN_TRAVEL) {
            finishBoxProbing_ = false;
            straightUs_ = 0;
            if (!eligibleBump) finishMarkerUs_ += dtUs;
            base_ = 0;
            motorSigns_ = {};
            output.state = FollowState::Ambiguous;
            if (finishMarkerUs_ >= LINE_FINISH_MARKER_US) output.fault = "FINISH_MARKER";
            return output;
        }
        finishMarkerUs_ = 0;
        const bool cornerAmbiguous = line.reading == LineReading::Ambiguous && digital && !interrupted_ &&
                                     direction_ != 0 && digitalEdgeDirection_ == direction_ &&
                                     (nowUs - digitalEdgeAt_ <= 200000u) &&
                                     (line.blackCount < SENSOR_COUNT || allowAllBlack);
        if (cornerAmbiguous) {
            finishBoxProbing_ = false;
            straightUs_ = 0;
            if (!ambiguity_) ambiguityAt_ = nowUs;
            ambiguity_ = true;
            const unsigned cornerAmbigLimit = allowAllBlack ? LINE_AMBIGUITY_LIMIT_US : LINE_AMBIGUITY_LIMIT_US * 2;
            if (nowUs - ambiguityAt_ < cornerAmbigLimit) {
                output.state = FollowState::Tracking;
                curveLevel_ = 1.0f;
                base_ = std::min(static_cast<float>(pivotFwdLimit) * 0.22f, 28.0f);
                output.base = base_;
                output.error = static_cast<float>(direction_) * 2.0f;
                const float shapedError = shapeDigitalError(output.error);
                const int reverse = pivotRevLimit;
                const float bound = std::min(steeringLimit(wheelCeiling(settings), reverse),
                                             static_cast<float>(pivotFwdLimit));
                pid_.configure({settings.kp, 0.0f, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(shapedError, 0.0f, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, reverse, nowUs, settings), false);
            }
        }
        const bool finishBoxEligible = line.reading == LineReading::Missing && digital && !interrupted_ &&
                                       (inFinishApproach ||
                                        (bumpCount_ >= 3 && hasValidHistory_ && !lastOuter_ &&
                                         std::abs(lastError_) <= 1.05f && noEdgeUs_ >= 100000u) ||
                                        (courseStage_ == 3 && hasValidHistory_ && !lastOuter_ &&
                                         std::abs(lastError_) <= 1.05f &&
                                         runTimeUs_ >= LINE_FINISH_BOX_MIN_RUN_US &&
                                         effectiveTravel_ >= LINE_FINISH_BOX_MIN_TRAVEL &&
                                         noEdgeUs_ >= LINE_FINISH_BOX_APPROACH_US));
        if (line.reading == LineReading::Missing && digital && !interrupted_ &&
            (finishBoxProbing_ || finishBoxEligible)) {
            if (!finishBoxProbing_) {
                finishBoxProbing_ = true;
                finishBoxStartedAt_ = nowUs;
            }
            finishBorderUs_ = 0;
            ambiguity_ = false;
            straightUs_ = 0;
            gapBridging_ = false;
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
        // Use the START-anchored outer route during a short optical dropout.
        // Finish-box, marker and latched intersection handling above take precedence.
        if (digital && launchedFromBox_ && hasValidHistory_ && !interrupted_ &&
            line.reading == LineReading::Missing && !lastOuter_ &&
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
                pid_.configure({settings.kp, PID_KI, settings.kd, PID_INTEGRAL_LIMIT, bound});
                const auto pid = pid_.updateWithRate(shapedError, derivative_, dt, 0.0f);
                if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
                output.p = pid.p;
                output.i = pid.i;
                output.d = pid.d;
                return finishStep(drive(output, pid.output, 0, nowUs, settings), false);
            }
        }
        straightUs_ = 0;
        if (!interrupted_) {
            interrupted_ = true;
            interruptedAt_ = gapBridging_ ? gapStartedAt_ : nowUs;
            cornerLatchDirection_ = 0;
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
            if (line.blackCount == SENSOR_COUNT) cornerLatchDirection_ = 0;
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
        const bool turnLeft = direction < 0;
        const unsigned outerWheel = turnLeft ? 1u : 0u;
        const unsigned innerWheel = turnLeft ? 0u : 1u;
        const unsigned outerStartIdx = 2u * outerWheel;
        const unsigned innerRevStartIdx = 2u * innerWheel + 1u;
        int fwdEffort = pivotFwdLimit;
        int revEffort = pivotRevLimit;
        if (settings.start[outerStartIdx] > 0) {
            fwdEffort = std::min(LINE_SEARCH_PWM_LIMIT,
                                 std::max(fwdEffort, settings.start[outerStartIdx] + (recentDigitalEdge ? 35 : 20)));
        }
        if (settings.start[innerRevStartIdx] > 0) {
            revEffort = std::min(LINE_REVERSE_PWM_LIMIT,
                                 std::max(revEffort, settings.start[innerRevStartIdx] + (recentDigitalEdge ? 25 : 15)));
        }
        const int outerCmd = std::clamp(wheelDuty(static_cast<float>(fwdEffort), outerWheel, nowUs, settings),
                                        0, LINE_SEARCH_PWM_LIMIT);
        const int innerCmd = std::clamp(wheelDuty(-static_cast<float>(revEffort), innerWheel, nowUs, settings),
                                        -LINE_REVERSE_PWM_LIMIT, 0);
        output.correction = static_cast<float>(direction * fwdEffort);
        if (outerCmd == 0 || innerCmd == 0) {
            output.left = output.right = 0;
        } else if (turnLeft) {
            output.left = innerCmd;
            output.right = outerCmd;
        } else {
            output.left = outerCmd;
            output.right = innerCmd;
        }
        return finishStep(output, false);
    }

    bumpCrossUs_ = 0;
    inBumpPulse_ = false;
    bumpClearUs_ = std::min(bumpClearUs_ + dtUs, 5000000u);
    if (digital && gapBridging_ && (nowUs - gapStartedAt_ >= 10000u) &&
        (bumpSlowUs_ > 0 || straightUs_ >= LINE_STRAIGHT_BOOST_DELAY_US) &&
        std::abs(line.position) <= 0.6f) {
        bumpSlowUs_ = LINE_BUMP_HOLD_US;
        output.bumpActive = true;
    }
    if (holdThinBorder && (line.sharpCorner || line.blackCount >= 3)) {
        finishBorderUs_ += dtUs;
        ambiguity_ = false;
        straightUs_ = 0;
        finishMarkerUs_ = 0;
        return driveFinishStraight(output, false, inStartExitBorder && !inFinishApproach);
    }
    finishBorderUs_ = 0;
    gapBridging_ = false;
    ambiguity_ = false;
    finishBoxProbing_ = false;
    finishMarkerUs_ = 0;
    hasValidHistory_ = true;
    output.error = INVERT_PID_ERROR ? -line.position : line.position;
    const float magnitude = std::abs(output.error);
    if (line.outer || line.sharpCorner) {
        noEdgeUs_ = 0;
    } else if (!interrupted_ && magnitude <= 1.1f) {
        noEdgeUs_ = std::min(noEdgeUs_ + dtUs, 5000000u);
        if (digital && noEdgeUs_ >= 220000u && magnitude <= 0.65f) {
            bumpGraceUs_ = 25000u;
        }
    }
    if (digital && !interrupted_ &&
        ((bumpCount_ >= 3 && noEdgeUs_ >= 100000u) ||
         (courseStage_ == 3 && runTimeUs_ >= LINE_FINISH_BOX_MIN_RUN_US &&
          effectiveTravel_ >= LINE_FINISH_BOX_MIN_TRAVEL &&
          noEdgeUs_ >= LINE_FINISH_BOX_APPROACH_US)) &&
        !line.outer && !line.sharpCorner && magnitude <= 1.05f) {
        finishApproachArmed_ = true;
        finishApproachAt_ = nowUs;
    }
    if (digital && !interrupted_) {
        const int turnDir = (line.outer || line.sharpCorner || magnitude >= 1.0f) ? sign(output.error) : 0;
        if (turnDir != 0) {
            gearStraightUs_ = 0;
            if (lastTurnDir_ != 0 && turnDir == -lastTurnDir_ &&
                (nowUs - lastTurnAt_ <= LINE_GEAR_FLIP_WINDOW_US)) {
                gearFlipCount_ = std::min(gearFlipCount_ + 1, 10u);
                if (gearFlipCount_ >= 2) {
                    gearModeUs_ = LINE_GEAR_HOLD_US;
                    output.gearActive = true;
                }
            } else if (lastTurnDir_ != 0 && (nowUs - lastTurnAt_ > LINE_GEAR_FLIP_WINDOW_US)) {
                gearFlipCount_ = 0;
            }
            lastTurnDir_ = turnDir;
            lastTurnAt_ = nowUs;
        } else if (magnitude <= 0.40f && !line.outer && !line.sharpCorner) {
            gearStraightUs_ = std::min(gearStraightUs_ + dtUs, 2000000u);
            if (gearStraightUs_ >= LINE_GEAR_EXIT_STRAIGHT_US) {
                gearModeUs_ = 0;
                gearFlipCount_ = 0;
                output.gearActive = false;
            }
        }
    }
    const auto finishPosition = [&](FollowOutput result) {
        return finishStep(result, true);
    };
    const bool leftCornerEntry = line.black[2] && line.black[0] && !line.black[4];
    const bool rightCornerEntry = line.black[2] && line.black[4] && !line.black[0];
    const bool isBranchOrCornerEntry = digital && !interrupted_ && cornerLatchDirection_ == 0 &&
                                       gearModeUs_ == 0 &&
                                       line.sharpCorner && (leftCornerEntry || rightCornerEntry) &&
                                       (pendingBranchDir_ != 0 ||
                                        (line.blackCount <= 3 && !lastOuter_ &&
                                         std::abs(lastError_) <= 0.75f));
    if (interrupted_ || !isBranchOrCornerEntry) {
        if (!line.outer && !line.sharpCorner && magnitude <= 0.6f) pendingBranchDir_ = 0;
    } else {
        if (pendingBranchDir_ == 0) {
            pendingBranchDir_ = sign(output.error);
            pendingBranchAt_ = nowUs;
        }
        direction_ = pendingBranchDir_;
        digitalEdgeDirection_ = pendingBranchDir_;
        digitalEdgeAt_ = nowUs;
        lastOuter_ = true;
        if (nowUs - pendingBranchAt_ < LINE_CORNER_PROBE_US) {
            straightUs_ = 0;
            output.state = FollowState::Tracking;
            output.error = 0.0f;
            const float target = std::min(settings.speed * 0.72f, 115.0f);
            base_ = std::clamp(target, std::max(0.0f, base_ - 6000.0f * dt), base_ + 400.0f * dt);
            output.base = base_;
            const float bound = steeringLimit(wheelCeiling(settings), 0);
            pid_.configure({settings.kp, PID_KI, settings.kd, PID_INTEGRAL_LIMIT, bound});
            const auto pid = pid_.updateWithRate(0.0f, 0.0f, dt, 0.0f);
            if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
            output.p = pid.p;
            output.i = pid.i;
            output.d = pid.d;
            return finishPosition(drive(output, pid.output, 0, nowUs, settings));
        }
    }
    if (digital && !interrupted_ && cornerLatchDirection_ != 0 && (nowUs - cornerLatchAt_ <= 200000u)) {
        if (!line.sharpCorner) {
            cornerLatchDirection_ = 0;
        } else if (line.sharpCorner && sign(output.error) == -cornerLatchDirection_ && magnitude >= 1.4f) {
            straightUs_ = 0;
            pendingBranchDir_ = 0;
            output.state = FollowState::Tracking;
            curveLevel_ = 1.0f;
            base_ = std::min(static_cast<float>(pivotFwdLimit) * 0.22f, 28.0f);
            output.base = base_;
            output.error = static_cast<float>(cornerLatchDirection_) * 2.0f;
            direction_ = cornerLatchDirection_;
            digitalEdgeDirection_ = cornerLatchDirection_;
            digitalEdgeAt_ = nowUs;
            lastOuter_ = true;
            ambiguity_ = false;
            const float shapedError = shapeDigitalError(output.error);
            const int reverse = pivotRevLimit;
            const float bound = std::min(steeringLimit(wheelCeiling(settings), reverse),
                                         static_cast<float>(pivotFwdLimit));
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
    if (line.sharpCorner || line.outer) {
        curveLevel_ = std::max(curveLevel_, instCurve);
    } else if (instCurve > curveLevel_) {
        curveLevel_ = std::min(1.0f, curveLevel_ + (instCurve - curveLevel_) * std::min(1.0f, dt / 0.025f));
    } else if (magnitude <= 1.0f) {
        curveLevel_ = std::max(instCurve, curveLevel_ - dt / 0.18f);
    }
    // At cruising duty the digital array can move from center to an edge in two steps.
    // Anticipate outward motion for braking only, leaving PID on the measured position.
    const float cruiseFraction = digital ? unit((base_ - 100.0f) / 50.0f) : 0.0f;
    const float outwardRate = std::max(0.0f, sign(output.error) * derivative_);
    const float lookahead = cruiseFraction * std::min(0.5f, outwardRate * LINE_DERIVATIVE_TAU_S);
    const float risk = std::max({unit((magnitude + lookahead) / 1.9f), unit(std::abs(derivative_) / 22.0f) * 0.75f,
                                 unit((0.68f - line.confidence) / 0.50f), line.outer ? 0.65f : 0.0f,
                                 digital ? curveLevel_ * 0.55f : 0.0f});
    if (digital && bumpSlowUs_ == 0 && gearModeUs_ == 0 &&
        output.state == FollowState::Tracking && magnitude <= 0.15f &&
        !line.outer && !line.sharpCorner && curveLevel_ < 0.20f) {
        straightUs_ = std::min(straightUs_ + dtUs, 5000000u);
    } else {
        straightUs_ = 0;
    }
    const bool fastDrift = digital && base_ > 80.0f && magnitude >= 1.35f &&
                           sign(derivative_) == sign(output.error) && std::abs(derivative_) >= 9.0f;
    float target = settings.speed * (1.0f - (digital ? 0.60f : 0.62f) * risk);
    if (digital && bumpSlowUs_ == 0 && gearModeUs_ == 0 &&
        straightUs_ >= LINE_STRAIGHT_BOOST_DELAY_US && magnitude <= 0.15f &&
        risk < 0.25f && (settings.speed < 135 || runTimeUs_ >= 900000u)) {
        const float boostCap = static_cast<float>(std::min(MAX_SPEED - 10, settings.speed + LINE_STRAIGHT_BOOST_PWM));
        const float boostElapsedS = (straightUs_ - LINE_STRAIGHT_BOOST_DELAY_US) * 0.000001f;
        const float straightTarget = std::min(boostCap, static_cast<float>(settings.speed) + LINE_STRAIGHT_BOOST_RATE * boostElapsedS);
        target = std::max(target, straightTarget * (1.0f - 0.5f * risk));
    }
    if (digital) {
        if (line.sharpCorner) target = std::min(target, std::min(static_cast<float>(pivotFwdLimit) * 0.22f, 28.0f));
        else if (line.outer || magnitude >= 1.4f) target = std::min(target, std::min(static_cast<float>(pivotFwdLimit) * 0.34f, 40.0f));
        else if (fastDrift) target = std::min(target, std::min(settings.speed * 0.52f, 56.0f));
        else if (magnitude >= 0.9f) {
            target = std::min(target, std::min(settings.speed * 0.72f, 118.0f));
            if (!interrupted_ && output.error > 0.0f && magnitude <= 1.1f && std::abs(derivative_) < 8.0f) {
                target = std::max(target, std::min(settings.speed * 0.80f, 132.0f));
            }
        }
    }
    if (gearModeUs_ > 0) {
        output.gearActive = true;
        target = std::min(target, std::max(85.0f, static_cast<float>(pivotFwdLimit) * 0.85f));
    }
    if (bumpSlowUs_ > 0) {
        output.bumpActive = true;
        target = std::min(target, static_cast<float>(settings.bumpSpeed));
    }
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
    if (digital && (line.outer || line.sharpCorner || magnitude >= 1.4f) && target < base_) {
        base_ = target;
    } else {
        float maxDrop = fastDrift ? 18000.0f * dt :
                              ((digital && magnitude >= 0.9f) ? 14000.0f * dt : (4000.0f + 20000.0f * lookahead) * dt);
        if (bumpSlowUs_ > 0 && base_ > settings.bumpSpeed) maxDrop = std::max(maxDrop, 12000.0f * dt);
        const float maxRise = (base_ < 1.0f) ? 2400.0f * dt
                                             : ((digital && curveLevel_ > 0.2f) ? 420.0f * dt : 1100.0f * dt);
        base_ = std::clamp(target, std::max(0.0f, base_ - maxDrop), base_ + maxRise);
    }
    output.base = base_;
    const float trim = (interrupted_ || base_ < 20.0f || (digital && magnitude >= 1.4f)) ? 0.0f :
                       std::clamp(static_cast<float>(settings.trim), -base_ * 0.25f, base_ * 0.25f);
    const float ki = output.state == FollowState::Tracking ? PID_KI : 0.0f;
    if (digital && output.state == FollowState::Tracking && magnitude < 0.25f) {
        pid_.decayIntegral(std::max(0.0f, 1.0f - dt / 0.12f));
    }
    const float shapedError = digital ? shapeDigitalError(output.error) : output.error;
    const float demand = settings.kp * shapedError + ki * pid_.integral() + settings.kd * derivative_ + trim;
    const float edgeEnter = digital ? DIGITAL_SHARP_EDGE_POSITION : LINE_EDGE_REVERSE_ENTER;
    reverseAtEdge_ = ((line.outer || line.sharpCorner) && sign(demand) == sign(output.error) &&
                      magnitude >= (reverseAtEdge_ ? LINE_EDGE_REVERSE_EXIT : edgeEnter)) || fastDrift;
    const int reverse = (interrupted_ || reverseAtEdge_) ? pivotRevLimit : 0;
    const float bound = steeringLimit(wheelCeiling(settings), reverse);
    // While reacquiring, cap steering at the reverse limit so there is no forward demand.
    // On sharp edges/corners, keep turn <= base_ + reverse so drive() does not pull base_ upward.
    const float pidLimit = interrupted_ ? std::min(bound, static_cast<float>(reverse))
                                        : ((reverseAtEdge_ || line.sharpCorner)
                                               ? std::min(bound, base_ + static_cast<float>(reverse))
                                               : bound);
    pid_.configure({settings.kp, ki, settings.kd, PID_INTEGRAL_LIMIT, pidLimit});
    const auto pid = pid_.updateWithRate(shapedError, derivative_, dt, trim);
    if (!pid.valid) { output.fault = "PID_INVALID"; return output; }
    output.p = pid.p;
    output.i = pid.i;
    output.d = pid.d;
    return finishPosition(drive(output, pid.output, reverse, nowUs, settings));
}
