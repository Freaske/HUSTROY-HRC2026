#pragma once
#include <algorithm>
#include "hrc_course.h"

void runPureLogicChecks() {
    const auto pattern = [](const std::string& bits) {
        std::array<bool, SENSOR_COUNT> values{};
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) values[i] = bits[i] == '1';
        return analyzeSensorPattern(values);
    };
    assert(pattern("00100").position == 0 && pattern("00100").direction == LineDirection::FORWARD);
    assert(pattern("01100").position == -0.5f && pattern("01100").direction == LineDirection::LEFT);
    assert(pattern("00110").position == 0.5f && pattern("00110").direction == LineDirection::RIGHT);
    assert(pattern("00000").state == LineState::LINE_LOST);
    assert(pattern("11111").allActive && pattern("11111").state == LineState::INTERSECTION);
    assert(pattern("10001").state == LineState::INTERSECTION);
    assert(pattern("01110").direction == LineDirection::FORWARD);
    assert(!pattern("01010").valid);
    for (unsigned int mask = 0; mask < 32; ++mask) {
        std::string bits(5, '0');
        int sum = 0;
        int count = 0;
        for (int i = 0; i < 5; ++i) if (mask & (1u << i)) {
            bits[i] = '1'; sum += i - 2; ++count;
        }
        const auto frame = pattern(bits);
        assert(frame.activeCount == count);
        if (count) assert(std::abs(frame.position - static_cast<float>(sum) / count) < 0.0001f);
        if (frame.state == LineState::LINE_DETECTED) assert(frame.valid && frame.position >= -2 && frame.position <= 2);
    }
    const std::array<int, 5> thresholds{{2000, 2100, 2200, 2300, 2400}};
    const std::array<int, 5> analog{{1000, 1000, 3000, 1000, 1000}};
    const std::array<int, 5> digital{{1, 1, 0, 1, 1}};
    auto frame = interpretSensorRaw(analog, SensorInputMode::ANALOG_AO, thresholds, false, true);
    assert(frame.valid && frame.rawAvailable && frame.position == 0 && frame.activeCount == 1);
    frame = interpretSensorRaw(digital, SensorInputMode::DIGITAL_DO, thresholds, true, true);
    assert(frame.valid && frame.activeCount == 1 && frame.active[2]);
    frame = interpretSensorRaw(analog, SensorInputMode::ANALOG_AO, thresholds, false, false);
    assert(frame.rawAvailable && !frame.valid && frame.active[2] && frame.state == LineState::INVALID);
    auto invalid = analog;
    invalid[1] = 4096;
    assert(!interpretSensorRaw(invalid, SensorInputMode::ANALOG_AO, thresholds, false, true).valid);
    invalid[1] = -1;
    assert(!interpretSensorRaw(invalid, SensorInputMode::ANALOG_AO, thresholds, false, true).valid);
    invalid = digital; invalid[0] = 2;
    assert(!interpretSensorRaw(invalid, SensorInputMode::DIGITAL_DO, thresholds, false, true).valid);
    auto badThresholds = thresholds; badThresholds[2] = 0;
    assert(!interpretSensorRaw(analog, SensorInputMode::ANALOG_AO, badThresholds, false, true).valid);
    auto boundary = thresholds;
    assert(interpretSensorRaw(boundary, SensorInputMode::ANALOG_AO, thresholds, false, true).allActive);
    const std::array<int, 5> benchThresholds{{265, 291, 284, 325, 550}};
    const std::array<bool, 5> splitLine{{true, false, true, false, false}};
    const std::array<int, 5> noisyLine{{268, 278, 351, 318, 359}};
    frame = interpretSensorRaw(noisyLine, SensorInputMode::ANALOG_AO, benchThresholds, false, true);
    assert(!frame.valid && frame.activeCount == 2 && frame.active == splitLine && frame.raw == noisyLine);
    const std::array<int, 5> shiftedLine{{282, 289, 332, 300, 327}};
    frame = interpretSensorRaw(shiftedLine, SensorInputMode::ANALOG_AO, benchThresholds, false, true);
    assert(!frame.valid && frame.activeCount == 2 && frame.active == splitLine && frame.raw == shiftedLine);
    auto ambiguous = noisyLine;
    ambiguous[0] = 320;
    assert(!interpretSensorRaw(ambiguous, SensorInputMode::ANALOG_AO, benchThresholds, false, true).valid);
    auto invertedNoise = benchThresholds;
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) invertedNoise[i] = 2 * benchThresholds[i] - noisyLine[i];
    frame = interpretSensorRaw(invertedNoise, SensorInputMode::ANALOG_AO, benchThresholds, true, true);
    assert(!frame.valid && frame.activeCount == 2 && frame.active == splitLine);

    PidController pid({20, 0, 0, 2, 50});
    assert(pid.update(0.5f, 0.02f).output == 10);
    assert(pid.update(2, 0.02f).output == 40);
    assert(pid.update(-2, 0.02f).output == -40);
    PidController derivative({0, 0, 1, 2, 100});
    assert(derivative.update(1, 0.02f).d == 0);
    assert(std::abs(derivative.update(1.5f, 0.1f).output - 5) < 0.0001f);
    derivative.reset();
    assert(derivative.update(-1, 0.02f).d == 0);
    PidController integral({0, 2, 0, 0.25f, 50});
    integral.update(1, 0.1f);
    assert(std::abs(integral.update(1, 0.1f).output - 0.4f) < 0.0001f);
    for (int i = 0; i < 100; ++i) integral.update(1, 0.1f);
    assert(std::abs(integral.integral() - 0.25f) < 0.0001f);
    PidController saturated({100, 10, 0, 2, 5});
    for (int i = 0; i < 100; ++i) assert(saturated.update(2, 0.02f).output == 5);
    assert(saturated.integral() == 0);
    assert(saturated.update(-2, 0.02f).output == -5);
    PidController iOnly({0, 10, 0, 2, 5});
    assert(iOnly.update(1, 1).output == 5 && iOnly.integral() == 0);
    PidController withTrim({0, 10, 0, 2, 5});
    assert(withTrim.updateWithRate(1, 0, 0.1f, 4.5f).output == 5 && withTrim.integral() == 0);
    assert(withTrim.updateWithRate(-1, 0, 0.1f, 4.5f).output == 3.5f && withTrim.integral() < 0);
    assert(!pid.update(1, 0).valid);
    assert(!pid.update(1, 2).valid);
    assert(!pid.update(std::numeric_limits<float>::quiet_NaN(), 0.02f).valid);
    assert(!pid.update(std::numeric_limits<float>::infinity(), 0.02f).valid);
    PidController badPid({std::numeric_limits<float>::infinity(), 0, 0, 2, 50});
    assert(!badPid.update(1, 0.02f).valid);
    assert(forwardCorrectionLimit(50, 150, 100) == 50);
    assert(forwardCorrectionLimit(140, 150, 100) == 75);
    assert(forwardCorrectionLimit(150, 150, 50) == 50);
    assert(forwardCorrectionLimit(151, 150, 50) == 0);
    const auto speeds = mixForwardSpeeds(50, 20, 150);
    assert(speeds.valid && speeds.left == 70 && speeds.right == 30);
    const auto saturatedRight = mixForwardSpeeds(150, 20, 150);
    const auto saturatedLeft = mixForwardSpeeds(150, -20, 150);
    assert(saturatedRight.valid && saturatedRight.left == 150 && saturatedRight.right == 110);
    assert(saturatedLeft.valid && saturatedLeft.left == 110 && saturatedLeft.right == 150);
    assert(mixForwardSpeeds(50, 1000, 150).left == 150);
    assert(mixForwardSpeeds(50, 1000, 150).right == 0);
    assert(!mixForwardSpeeds(50, std::numeric_limits<float>::quiet_NaN(), 150).valid);
    assert(hrc::qual2026::segmentCount > 0 && hrc::qual2026::totalLengthMm() > 5000.0);
    assert(std::string(hrc::courseZoneName(hrc::CourseZone::Gear)) == "GEAR");
}

void runLineV5LogicChecks() {
    assert(lineCalibrationValid(LINE_BENCH_CALIBRATION));
    auto broken = LINE_BENCH_CALIBRATION;
    broken.coordinates[2] = broken.coordinates[1];
    assert(!lineCalibrationValid(broken));
    auto sample = [](const std::array<int, SENSOR_COUNT>& raw) {
        return observeLine(interpretSensorRaw(raw, SensorInputMode::ANALOG_AO, SENSOR_ANALOG_THRESHOLDS,
                                              false, true), SensorInputMode::ANALOG_AO, LINE_BENCH_CALIBRATION);
    };
    const LineCalibration weak{{{209, 228, 234, 230, 272}}, {{304, 350, 342, 357, 2273}},
                               {{251, 267, 274, 278, 731}}, {{-2, -1, 0, 1, 2}}};
    assert(lineCalibrationValid(weak));
    auto noisy = weak;
    noisy.floor[0] = 260;
    assert(!lineCalibrationValid(noisy));
    const auto weakSample = [&](const std::array<int, SENSOR_COUNT>& raw) {
        return observeLine(interpretSensorRaw(raw, SensorInputMode::ANALOG_AO, SENSOR_ANALOG_THRESHOLDS,
                                              false, true), SensorInputMode::ANALOG_AO, weak);
    };
    assert(weakSample(weak.white).reading == LineReading::Missing);
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
        auto onLine = weak.white;
        onLine[i] = weak.black[i];
        const auto observed = weakSample(onLine);
        assert(observed.reading == LineReading::Position && observed.black[i] &&
               observed.position == weak.coordinates[i]);
    }
    const auto white = LINE_BENCH_CALIBRATION.white;
    auto raw = white;
    raw[2] = 590; // Historical S3 false positive with the legacy 572-count threshold.
    assert(sample(raw).reading == LineReading::Missing && !sample(raw).signal && sample(raw).blackCount == 0);
    raw[2] = 2550;
    raw[3] = 1500; // Useful analog edge below the legacy binary threshold.
    const auto interpolated = sample(raw);
    assert(interpolated.reading == LineReading::Position && interpolated.position > 0.20f &&
           interpolated.position < 0.40f && interpolated.confidence > 0.5f);
    assert(interpolated.blackCount == 1 && interpolated.black[2]);
    raw = white;
    raw.front() = raw.back() = 3500;
    assert(sample(raw).reading == LineReading::Ambiguous && sample(raw).signal);
    assert(sample(LINE_BENCH_CALIBRATION.black).reading == LineReading::Ambiguous);
    raw[2] = 5000;
    assert(sample(raw).reading == LineReading::Invalid);

    LineFollower follow;
    auto settings = tuningParameters();
    settings.trim = 0;
    settings.start = {25, 30, 30, 35};
    settings.sustain = {15, 20, 20, 25};
    raw = white;
    raw[2] = LINE_BENCH_CALIBRATION.black[2];
    const auto center = sample(raw);
    unsigned now = 0;
    auto tick = [&](const LineObservation& line) { now += LINE_PERIOD_US; return follow.update(line, settings, now, LINE_PERIOD_US); };
    auto result = tick(center);
    assert(result.d == 0 && result.left == 25 && result.right == 30);
    result = tick(center);
    assert(result.left == 25 && result.right == 30);
    for (int i = 0; i < 30; ++i) result = tick(center);
    assert(result.left == 60 && result.right == 60);
    const auto missing = sample(white);
    result = tick(missing);
    assert(result.state == FollowState::Search && result.left == 0 && result.right == 0);
    tick(missing);
    result = tick(missing);
    assert(result.base == 0 && result.left + result.right <= 0);
    result = tick(center);
    assert(result.state == FollowState::Recover && result.d == 0 && result.left == 0 && result.right == 0);
    result = tick(missing);
    assert(result.state == FollowState::Search && result.base == 0);
    for (unsigned i = 0; i < LINE_REACQUIRE_SAMPLES; ++i) result = tick(center);
    assert(result.state == FollowState::Recover && result.base < 0.48f * settings.speed);
    for (unsigned i = 0; i < LINE_SETTLE_US / LINE_PERIOD_US; ++i) result = tick(center);
    assert(result.state == FollowState::Tracking && result.base < settings.speed);
    assert(follow.update(center, settings, now + LINE_STALE_US, LINE_STALE_US).fault);

    if (SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO) {
        LineFollower digitalFollow;
        unsigned digitalNow = 0;
        const auto digitalTick = [&](const LineObservation& line) {
            digitalNow += LINE_PERIOD_US;
            return digitalFollow.update(line, settings, digitalNow, LINE_PERIOD_US);
        };
        const auto digitalSample = [](const std::array<int, SENSOR_COUNT>& raw) {
            return observeLine(interpretSensorRaw(raw, SensorInputMode::DIGITAL_DO, {}, false, true),
                               SensorInputMode::DIGITAL_DO, LINE_BENCH_CALIBRATION);
        };
        const auto leftEdge = digitalSample(INVERT_PID_ERROR ? std::array<int, SENSOR_COUNT>{0,0,0,1,1} :
                                                              std::array<int, SENSOR_COUNT>{1,1,0,0,0});
        const auto rightEdge = digitalSample(INVERT_PID_ERROR ? std::array<int, SENSOR_COUNT>{1,1,0,0,0} :
                                                               std::array<int, SENSOR_COUNT>{0,0,0,1,1});
        const auto blank = digitalSample({0,0,0,0,0});
        digitalTick(leftEdge); // One trustworthy outer pair is enough to remember the bend.
        result = digitalTick(blank);
        assert(result.state == FollowState::Search && result.left < 0 && result.right > 0);
        const unsigned lostAt = digitalNow;
        while (digitalNow - lostAt <= LINE_PRIMARY_SEARCH_US) result = digitalTick(blank);
        assert(result.left < 0 && result.right > 0);
        while (digitalNow - lostAt <= LINE_DO_EDGE_SEARCH_US) result = digitalTick(blank);
        assert(result.left > 0 && result.right < 0); // Secondary search reverses in the opposite direction.

        digitalTick(leftEdge);
        digitalTick(rightEdge);
        result = digitalTick(leftEdge);
        assert(result.state == FollowState::Recover && result.left == 0 && result.right == 0);
        digitalTick(leftEdge);
        assert(result.left == 0 && result.right == 0);
        result = digitalTick(leftEdge);
        assert(result.state == FollowState::Recover && result.base > 0 && result.right > result.left);

        // 1. DO sharp corner patterns vs true ambiguous patterns
        const auto checkCorner = [&](const std::array<int, SENSOR_COUNT>& bits, int expectedSign, float minMag) {
            const auto obs = digitalSample(bits);
            const float expectedPos = INVERT_PID_ERROR ? -obs.position : obs.position;
            assert(obs.reading == LineReading::Position && obs.outer && obs.sharpCorner);
            assert(expectedPos * expectedSign > 0 && std::abs(obs.position) >= minMag);
        };
        const int dirRight = INVERT_PID_ERROR ? -1 : 1;
        checkCorner({1,1,1,1,0}, -dirRight, 1.9f);
        checkCorner({0,1,1,1,1}, dirRight, 1.9f);
        checkCorner({1,1,1,0,0}, -dirRight, 1.7f);
        checkCorner({0,0,1,1,1}, dirRight, 1.7f);
        checkCorner({1,0,1,0,0}, -dirRight, 1.7f);
        checkCorner({0,0,1,0,1}, dirRight, 1.7f);
        checkCorner({1,0,1,1,0}, -dirRight, 1.7f);
        checkCorner({0,1,1,0,1}, dirRight, 1.7f);
        checkCorner({1,0,0,1,0}, -dirRight, 1.7f);
        checkCorner({0,1,0,0,1}, dirRight, 1.7f);
        assert(digitalSample({1,1,1,1,1}).reading == LineReading::Ambiguous);
        assert(digitalSample({1,0,0,0,1}).reading == LineReading::Ambiguous);
        assert(digitalSample({0,1,0,1,0}).reading == LineReading::Ambiguous);

        // 2. DO inter-sensor gap bridging (01000 -> 00000 for < LINE_DO_GAP_BRIDGE_US -> 10000)
        LineFollower gapFollow;
        unsigned gapNow = 0;
        const auto gapTick = [&](const LineObservation& line) {
            gapNow += LINE_PERIOD_US;
            return gapFollow.update(line, settings, gapNow, LINE_PERIOD_US);
        };
        const auto leftInner = digitalSample(INVERT_PID_ERROR ? std::array<int, SENSOR_COUNT>{0,0,0,1,0} :
                                                                std::array<int, SENSOR_COUNT>{0,1,0,0,0});
        const auto centerDigital = digitalSample({0,0,1,0,0});
        for (int i = 0; i < 6; ++i) gapTick(centerDigital);
        result = gapTick(leftInner);
        assert(result.state == FollowState::Tracking);
        const unsigned gapStart = gapNow;
        while (gapNow - gapStart + LINE_PERIOD_US < LINE_DO_GAP_BRIDGE_US) {
            result = gapTick(blank);
            assert(result.state == FollowState::Tracking);
            assert(result.right > result.left);
        }
        result = gapTick(leftEdge);
        assert(result.state == FollowState::Tracking && result.d != 0);
        // Prolonged blank escalates to Search
        while (gapNow - gapStart < LINE_DO_GAP_BRIDGE_US + 3 * LINE_PERIOD_US) {
            result = gapTick(blank);
        }
        assert(result.state == FollowState::Search);

        // SPD 150: center-only history bridges a dropout without inventing a turn.
        LineFollower noisyFollow;
        auto noisySettings = settings;
        noisySettings.speed = 150;
        unsigned noisyNow = 0;
        const auto noisyTick = [&](const LineObservation& obs) {
            noisyNow += LINE_PERIOD_US;
            return noisyFollow.update(obs, noisySettings, noisyNow, LINE_PERIOD_US);
        };
        for (unsigned i = 0; i < 100; ++i) noisyTick(centerDigital);
        result = noisyTick(blank);
        assert(result.state == FollowState::Tracking && result.left == result.right && result.left > 0);
        for (unsigned i = 0; i <= LINE_DO_CENTER_GAP_BRIDGE_US / LINE_PERIOD_US; ++i) result = noisyTick(blank);
        assert(result.state == FollowState::Search && result.left == 0 && result.right == 0);
        for (int blanks : {2, 1}) {
            noisyTick(centerDigital);
            noisyTick(centerDigital);
            result = noisyTick(blank);
            assert(!result.fault && result.state == FollowState::Recover && !result.left && !result.right);
            if (blanks == 2) assert(noisyTick(blank).state == FollowState::Search);
        }
        result = noisyTick(centerDigital);
        assert(!result.fault && result.state == FollowState::Recover && result.base > 0);
        for (unsigned i = 0; i < LINE_SETTLE_US / LINE_PERIOD_US; ++i) result = noisyTick(centerDigital);
        assert(!result.fault && result.state == FollowState::Tracking);

        // 3. Dead-band steering anti-inversion with real FF={85,75,85,75}/{65,60,65,60}, SPD=90, TRIM=4
        auto floorSettings = tuningParameters();
        floorSettings.kp = PID_KP;
        floorSettings.kd = PID_KD;
        floorSettings.speed = 90;
        floorSettings.trim = 4;
        floorSettings.start = {{85, 75, 85, 75}};
        floorSettings.sustain = {{65, 60, 65, 60}};
        LineFollower floorFollow;
        unsigned floorNow = 0;
        const auto floorTick = [&](const LineObservation& line) {
            floorNow += LINE_PERIOD_US;
            return floorFollow.update(line, floorSettings, floorNow, LINE_PERIOD_US);
        };
        result = floorTick(centerDigital);
        assert(result.left >= 0 && !(result.left > 0 && result.right == 0));
        for (int i = 0; i < 15; ++i) {
            result = floorTick(centerDigital);
            assert(result.left >= 0 && !(result.left > 0 && result.right == 0));
        }
        const std::array<std::array<int, SENSOR_COUNT>, 3> leftPatterns{{
            {0,1,0,0,0}, {1,0,0,0,0}, {1,1,1,1,0}
        }};
        for (const auto& pat : leftPatterns) {
            const auto obs = digitalSample(pat);
            for (int i = 0; i < 10; ++i) {
                result = floorTick(obs);
                assert(result.right >= 0);
                if (i > 0) assert(result.right > 0 && result.right > result.left);
            }
            if (pat[0] && pat[1] && pat[2] && pat[3]) assert(result.left < 0);
        }
        const std::array<std::array<int, SENSOR_COUNT>, 3> rightPatterns{{
            {0,0,0,1,0}, {0,0,0,0,1}, {0,1,1,1,1}
        }};
        for (const auto& pat : rightPatterns) {
            const auto obs = digitalSample(pat);
            for (int i = 0; i < 10; ++i) {
                result = floorTick(obs);
                assert(result.left >= 0);
                if (i > 0) assert(result.left > 0 && result.left > result.right);
            }
            if (pat[1] && pat[2] && pat[3] && pat[4]) assert(result.right < 0);
        }

        // 4. High-speed curve braking + symmetric pivot reversal (SPD=170)
        auto fastSettings = floorSettings;
        fastSettings.speed = 170;
        LineFollower fastFollow;
        unsigned fastNow = 0;
        const auto fastTick = [&](const LineObservation& line) {
            fastNow += LINE_PERIOD_US;
            return fastFollow.update(line, fastSettings, fastNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 55; ++i) result = fastTick(centerDigital);
        assert(result.base > 120.0f);
        result = fastTick(digitalSample({1,0,0,0,0}));
        assert(result.base <= 40.0f && result.left <= 0 && result.right > result.left);
        result = fastTick(digitalSample({1,0,0,0,0}));
        assert(result.left < 0 && result.right > 0);
        for (int i = 0; i < 55; ++i) result = fastTick(centerDigital);
        assert(result.base > 120.0f);
        result = fastTick(digitalSample({0,0,0,0,1}));
        assert(result.base <= 40.0f && result.left > result.right && result.right <= 0);
        result = fastTick(digitalSample({0,0,0,0,1}));
        assert(result.left > 0 && result.right < 0);
        for (int i = 0; i < 55; ++i) result = fastTick(centerDigital);
        assert(result.base > 120.0f);
        result = fastTick(digitalSample({1,1,1,1,0}));
        assert(result.base <= 28.0f && result.left <= 0 && result.right > result.left);
        result = fastTick(digitalSample({1,1,1,1,0}));
        assert(result.left < 0 && result.right > 0);

        // At SPD 150, brake on the first center + adjacent eye after a boosted straight.
        for (const auto& shoulder : {digitalSample({0,1,1,0,0}), digitalSample({0,0,1,1,0})}) {
            LineFollower cruise;
            auto settings150 = floorSettings;
            settings150.speed = 150;
            unsigned elapsed = 0;
            while (elapsed < 1200000u) {
                elapsed += LINE_PERIOD_US;
                result = cruise.update(centerDigital, settings150, elapsed, LINE_PERIOD_US);
            }
            assert(result.base >= 170.0f);
            result = cruise.update(shoulder, settings150, elapsed + LINE_PERIOD_US, LINE_PERIOD_US);
            assert(!result.fault && result.state == FollowState::Tracking && result.base < 140.0f);
            assert((result.left - result.right) * result.error > 0);
        }

        // 5. Reacquiring a right sharp corner after Search must never trigger PID_INVALID
        fastTick(blank);
        result = fastTick(digitalSample({0,1,1,1,1}));
        assert(!result.fault && result.state == FollowState::Recover && result.left >= 0);
        result = fastTick(digitalSample({0,0,1,0,1}));
        assert(!result.fault && result.state == FollowState::Recover && result.left >= 0);

        // 6. No double-lift jerk on centered 00100 with FF=85/65, TRIM=4
        LineFollower straightFollow;
        unsigned straightNow = 0;
        const auto straightTick = [&](const LineObservation& line) {
            straightNow += LINE_PERIOD_US;
            return straightFollow.update(line, floorSettings, straightNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 40; ++i) {
            result = straightTick(centerDigital);
            assert(std::abs(result.left - result.right) <= 2 * floorSettings.trim + 2);
        }

        // 7. Progressive straightaway speed boost + early curve braking
        for (int i = 0; i < 90; ++i) result = straightTick(centerDigital);
        assert(result.base >= 110.0f && result.base <= MAX_SPEED - 10);
        result = straightTick(digitalSample({0,1,0,0,0}));
        assert(result.base <= 75.0f && result.right > result.left);
        result = straightTick(digitalSample({1,0,0,0,0}));
        assert(result.base <= 42.0f && result.left <= 0 && result.right > result.left);

        // 8. Center integral bleed-off on straightaways
        LineFollower bleedFollow;
        unsigned bleedNow = 0;
        const auto bleedTick = [&](const LineObservation& line) {
            bleedNow += LINE_PERIOD_US;
            return bleedFollow.update(line, floorSettings, bleedNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 40; ++i) result = bleedTick(digitalSample({0,1,0,0,0}));
        assert(result.i < -0.25f);
        for (int i = 0; i < 60; ++i) result = bleedTick(centerDigital);
        assert(std::abs(result.i) < 0.15f);

        // 9. HRC2026-c11 SPD=125 profile: boost to 150, wider 25 ms dead-zone bridge, R500 rolling, branch vs corners
        auto hrcSettings = floorSettings;
        hrcSettings.speed = 125;
        hrcSettings.pivotSpeed = 130;
        hrcSettings.bumpSpeed = LINE_BUMP_PWM;
        hrcSettings.kp = PID_KP;
        hrcSettings.kd = PID_KD;
        hrcSettings.trim = LINE_FOLLOW_STEER_TRIM;
        LineFollower hrcFollow;
        unsigned hrcNow = 0;
        const auto hrcTick = [&](const LineObservation& line) {
            hrcNow += LINE_PERIOD_US;
            return hrcFollow.update(line, hrcSettings, hrcNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 100; ++i) result = hrcTick(centerDigital);
        assert(result.base >= 145.0f && result.base <= 150.0f);
        // Brief center 00000 dead-zone (25 ms at high speed) stays Tracking instead of dropping to Search
        result = hrcTick(leftInner);
        for (int i = 0; i < 15; ++i) result = hrcTick(centerDigital);
        for (int i = 0; i < 5; ++i) {
            result = hrcTick(blank);
            assert(!result.fault && result.state == FollowState::Tracking && result.left > 0 && result.right > 0);
        }
        result = hrcTick(centerDigital);
        assert(result.state == FollowState::Tracking);
        // R500 smooth curve (00010): keeps both wheels rolling faster instead of hard inner cut
        for (int i = 0; i < 20; ++i) result = hrcTick(digitalSample({0,0,0,1,0}));
        assert(result.base >= 95.0f && result.left > result.right && result.right > 0);
        // T-junction: 00111 and 01111 hold straight during LINE_CORNER_PROBE_US and return cleanly to Tracking on 00100
        for (int i = 0; i < 30; ++i) result = hrcTick(centerDigital);
        for (int i = 0; i < 10; ++i) {
            const auto branchSample = (i % 2 == 0) ? digitalSample({0,0,1,1,1}) : digitalSample({0,1,1,1,1});
            result = hrcTick(branchSample);
            assert(result.state == FollowState::Tracking && result.left == result.right && result.right >= 85);
        }
        result = hrcTick(centerDigital);
        assert(result.state == FollowState::Tracking);
        // Left 90-degree corner: 11100 5 ticks -> blank enters symmetric left Pivot Turn
        for (int i = 0; i < 30; ++i) result = hrcTick(centerDigital);
        for (int i = 0; i < 5; ++i) result = hrcTick(digitalSample({1,1,1,0,0}));
        for (int i = 0; i < 4; ++i) result = hrcTick(blank);
        assert(result.state == FollowState::Search && result.left <= -95 && result.right >= 115);
        // After a right sharp corner latch, a clean left overshoot 11000 steers LEFT symmetrically
        for (int i = 0; i < 15; ++i) result = hrcTick(centerDigital);
        for (int i = 0; i < 20; ++i) result = hrcTick(digitalSample({0,1,1,1,1})); // Immediate right sharp pivot
        assert(result.base <= 30.0f && result.left >= 110 && result.right <= -60);
        result = hrcTick(digitalSample({1,1,0,0,0}));
        assert(result.left <= 0 && result.right >= 0); // Neutral sign-reversal tick when flipping both wheels
        result = hrcTick(digitalSample({1,1,0,0,0}));
        assert(result.left < 0 && result.right > 0);
        // 90-degree corner: 00111 5 ticks -> blank enters controlled right Search
        for (int i = 0; i < 30; ++i) result = hrcTick(centerDigital);
        for (int i = 0; i < 5; ++i) {
            result = hrcTick(digitalSample({0,0,1,1,1}));
        }
        for (int i = 0; i < 4; ++i) result = hrcTick(blank);
        assert(result.state == FollowState::Search && result.left >= 115 && result.left <= 165 &&
               result.right <= -95 && result.right >= -145);
        // Fast sweep S5 -> S3 -> S3 during Search coasts on ticks 1-2 and confirms Recover on tick 3
        result = hrcTick(digitalSample({0,0,0,0,1}));
        assert(result.state == FollowState::Recover && result.left == 0 && result.right == 0);
        result = hrcTick(centerDigital);
        assert(result.state == FollowState::Recover && result.left == 0 && result.right == 0);
        result = hrcTick(centerDigital);
        assert(result.state == FollowState::Recover && result.base > 0);
        // Mild left offset 01100 at SPD=125 keeps both wheels rolling; 01000 turns left cleanly
        for (int i = 0; i < 40; ++i) result = hrcTick(centerDigital);
        result = hrcTick(digitalSample({0,1,1,0,0}));
        assert(result.right > result.left && result.left >= 65 && result.right >= 120);
        for (int i = 0; i < 20; ++i) result = hrcTick(centerDigital);
        result = hrcTick(leftInner);
        assert(result.right > result.left && result.left >= 0 && result.right >= 120);
        // At BASE_SPEED=150, 01000 also rolls both wheels smoothly without snapping inner wheel to 5
        LineFollower fastStraight;
        auto fast150 = hrcSettings;
        fast150.speed = 150;
        unsigned fNow = 0;
        for (int i = 0; i < 60; ++i) {
            fNow += LINE_PERIOD_US;
            fastStraight.update(centerDigital, fast150, fNow, LINE_PERIOD_US);
        }
        result = fastStraight.update(leftInner, fast150, fNow + LINE_PERIOD_US, LINE_PERIOD_US);
        assert(result.right > result.left && result.left >= 65 && result.right >= 130);

        // 10. Finish detection by wide transverse black bar (FINISH_MARKER): ignored early, stops after lap budget
        LineFollower markerEarly;
        unsigned mNow = 0;
        for (int i = 0; i < 20; ++i) { mNow += LINE_PERIOD_US; markerEarly.update(centerDigital, hrcSettings, mNow, LINE_PERIOD_US); }
        FollowOutput mOut;
        for (unsigned i = 0; i < LINE_AMBIGUITY_LIMIT_US / LINE_PERIOD_US + 2 && !mOut.fault; ++i) {
            mNow += LINE_PERIOD_US;
            mOut = markerEarly.update(digitalSample({1,1,1,1,1}), hrcSettings, mNow, LINE_PERIOD_US);
        }
        assert(mOut.fault && std::string(mOut.fault) == "LINE_AMBIGUOUS");

        LineFollower markerLate;
        mNow = 0;
        for (unsigned i = 0; i < (LINE_FINISH_MARKER_MIN_RUN_US / LINE_PERIOD_US) + 30; ++i) {
            mNow += LINE_PERIOD_US;
            markerLate.update(centerDigital, hrcSettings, mNow, LINE_PERIOD_US);
        }
        mOut = {};
        for (unsigned i = 0; i < (LINE_FINISH_MARKER_US / LINE_PERIOD_US) + 5 && !mOut.fault; ++i) {
            mNow += LINE_PERIOD_US;
            mOut = markerLate.update(digitalSample({1,1,1,1,1}), hrcSettings, mNow, LINE_PERIOD_US);
        }
        assert(mOut.fault && std::string(mOut.fault) == "FINISH_MARKER");

        // 11. Finish detection by white Finish box (FINISH_BOX):
        // 11a: Reject premature 00000 before R500 + top straight + final 90-deg corner (enters Search instead)
        LineFollower boxPremature;
        unsigned pNow = 0;
        for (int i = 0; i < 1350; ++i) { // 6.75 s straight (Stage 0)
            pNow += LINE_PERIOD_US;
            boxPremature.update(centerDigital, hrcSettings, pNow, LINE_PERIOD_US);
        }
        FollowOutput pOut;
        for (int i = 0; i < 12; ++i) {
            pNow += LINE_PERIOD_US;
            pOut = boxPremature.update(blank, hrcSettings, pNow, LINE_PERIOD_US);
        }
        assert(!pOut.fault && pOut.state == FollowState::Search);

        // Even after R500 + top straight (Stage 2), blank BEFORE the final 90-deg corner must NOT finish
        LineFollower boxStage2;
        pNow = 0;
        for (int i = 0; i < 840; ++i) { pNow += LINE_PERIOD_US; boxStage2.update(centerDigital, hrcSettings, pNow, LINE_PERIOD_US); }
        for (int i = 0; i < 250; ++i) { pNow += LINE_PERIOD_US; boxStage2.update(digitalSample({0,0,0,1,0}), hrcSettings, pNow, LINE_PERIOD_US); }
        for (int i = 0; i < 80; ++i) { pNow += LINE_PERIOD_US; boxStage2.update(centerDigital, hrcSettings, pNow, LINE_PERIOD_US); }
        for (int i = 0; i < 12; ++i) {
            pNow += LINE_PERIOD_US;
            pOut = boxStage2.update(blank, hrcSettings, pNow, LINE_PERIOD_US);
        }
        assert(!pOut.fault && pOut.state == FollowState::Search);

        // 11b: Full 3-stage course -> glides straight at >= 85 PWM to center of Finish box and stops; cancels if line returns
        const auto runFullCourse = [&](LineFollower& follower, unsigned& now) {
            now = 0;
            for (int i = 0; i < 840; ++i) { now += LINE_PERIOD_US; follower.update(centerDigital, hrcSettings, now, LINE_PERIOD_US); }
            for (int i = 0; i < 240; ++i) { now += LINE_PERIOD_US; follower.update(digitalSample({0,0,0,1,0}), hrcSettings, now, LINE_PERIOD_US); }
            for (int i = 0; i < 80; ++i) { now += LINE_PERIOD_US; follower.update(centerDigital, hrcSettings, now, LINE_PERIOD_US); }
            for (int i = 0; i < 24; ++i) { now += LINE_PERIOD_US; follower.update(digitalSample({0,0,0,0,1}), hrcSettings, now, LINE_PERIOD_US); }
            for (int i = 0; i < 65; ++i) { now += LINE_PERIOD_US; follower.update(centerDigital, hrcSettings, now, LINE_PERIOD_US); }
        };
        LineFollower boxCancel;
        unsigned bNow = 0;
        runFullCourse(boxCancel, bNow);
        FollowOutput bOut;
        for (int i = 0; i < 20; ++i) {
            bNow += LINE_PERIOD_US;
            bOut = boxCancel.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
            assert(!bOut.fault && bOut.state == FollowState::Tracking &&
                   std::abs(bOut.left - bOut.right) <= 2 * std::abs(hrcSettings.trim) + 2 &&
                   bOut.left >= 80 && bOut.right >= 80);
        }
        bNow += LINE_PERIOD_US;
        bOut = boxCancel.update(centerDigital, hrcSettings, bNow, LINE_PERIOD_US);
        assert(!bOut.fault && bOut.state == FollowState::Tracking);

        LineFollower lateLine;
        runFullCourse(lateLine, bNow);
        for (int i = 0; i < 50; ++i) {
            bNow += LINE_PERIOD_US;
            lateLine.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
        }
        bNow += LINE_PERIOD_US;
        bOut = lateLine.update(centerDigital, hrcSettings, bNow, LINE_PERIOD_US);
        assert(!bOut.fault && bOut.left > 0 && bOut.right > 0);

        LineFollower boxStop;
        bNow = 0;
        runFullCourse(boxStop, bNow);
        bOut = {};
        const unsigned steadyTicks = (LINE_FINISH_BOX_BLANK_US - LINE_FINISH_BOX_DECEL_US) / LINE_PERIOD_US;
        for (unsigned i = 0; i < (LINE_FINISH_BOX_BLANK_US / LINE_PERIOD_US) + 5 && !bOut.fault; ++i) {
            bNow += LINE_PERIOD_US;
            bOut = boxStop.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
            if (!bOut.fault && i < steadyTicks - 1) assert(bOut.left >= 80 && bOut.right >= 80);
        }
        assert(bOut.fault && std::string(bOut.fault) == "FINISH_BOX");

        // Slightly off-center 00010 entry at Stage 3 also enters Finish Box reliably
        LineFollower boxOffset;
        bNow = 0;
        runFullCourse(boxOffset, bNow);
        bNow += LINE_PERIOD_US;
        boxOffset.update(digitalSample({0,0,0,1,0}), hrcSettings, bNow, LINE_PERIOD_US);
        bOut = {};
        for (unsigned i = 0; i < (LINE_FINISH_BOX_BLANK_US / LINE_PERIOD_US) + 5 && !bOut.fault; ++i) {
            bNow += LINE_PERIOD_US;
            bOut = boxOffset.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
        }
        assert(bOut.fault && std::string(bOut.fault) == "FINISH_BOX");

        // 12. White START-box launch + 3.5 mm (0.35 cm) box border traversal & far-edge finish safety
        LineFollower launchOk;
        launchOk.enableStartLaunch();
        unsigned lNow = 0;
        FollowOutput lOut;
        for (int i = 0; i < 40; ++i) {
            lNow += LINE_PERIOD_US;
            lOut = launchOk.update(blank, hrcSettings, lNow, LINE_PERIOD_US);
            assert(!lOut.fault && lOut.state == FollowState::Tracking && lOut.base <= LINE_START_LAUNCH_PWM);
        }
        assert(lOut.left > 0 && lOut.right > 0 && std::abs(lOut.left - lOut.right) <= 2 * std::abs(hrcSettings.trim) + 2);
        // Crossing the 3.5 mm START border (full or angled) stays straight instead of stopping or corner-pivoting
        for (const auto& borderSample : {digitalSample({1,1,1,1,1}), digitalSample({0,1,1,1,1})}) {
            lNow += LINE_PERIOD_US;
            lOut = launchOk.update(borderSample, hrcSettings, lNow, LINE_PERIOD_US);
            assert(!lOut.fault && lOut.state == FollowState::Tracking && lOut.left > 0 && lOut.right > 0);
        }
        for (int i = 0; i < 4; ++i) {
            lNow += LINE_PERIOD_US;
            lOut = launchOk.update(centerDigital, hrcSettings, lNow, LINE_PERIOD_US);
            assert(!lOut.fault && lOut.state == FollowState::Tracking);
        }
        // Even if 00100 briefly touches before crossing the 3.5 mm START border (11111), it keeps going straight
        for (int i = 0; i < 3; ++i) {
            lNow += LINE_PERIOD_US;
            lOut = launchOk.update(digitalSample({1,1,1,1,1}), hrcSettings, lNow, LINE_PERIOD_US);
            assert(!lOut.fault && lOut.state == FollowState::Tracking && lOut.left > 0 && lOut.right > 0);
        }
        for (int i = 0; i < 4; ++i) {
            lNow += LINE_PERIOD_US;
            lOut = launchOk.update(centerDigital, hrcSettings, lNow, LINE_PERIOD_US);
            assert(!lOut.fault && lOut.state == FollowState::Tracking);
        }

        // The map bridges the straight but cannot initiate a blind pivot at the first corner.
        LineFollower mapped;
        mapped.enableStartLaunch();
        unsigned mapNow = 0;
        auto mapSettings = hrcSettings;
        mapSettings.speed = 150;
        const auto mapTick = [&](const LineObservation& obs) {
            mapNow += LINE_PERIOD_US;
            return mapped.update(obs, mapSettings, mapNow, LINE_PERIOD_US);
        };
        float commandedMm = 0;
        auto mapOut = mapTick(centerDigital);
        while (commandedMm < 625) {
            commandedMm += (mapOut.left + mapOut.right) * 0.5f * 5.6f * LINE_PERIOD_US * 1e-6f;
            mapOut = mapTick(centerDigital);
        }
        bool sawSearch = false;
        for (unsigned i = 0; i < LINE_MAP_BRIDGE_US / LINE_PERIOD_US; ++i) {
            mapOut = mapTick(blank);
            assert(!mapOut.fault && mapOut.right >= 0);
            if (i == 0) assert(mapOut.left > 0 && mapOut.right > 0);
            sawSearch |= mapOut.state == FollowState::Search;
        }
        assert(sawSearch);
        mapOut = mapTick(blank);
        assert(mapOut.state == FollowState::Search);
        for (unsigned i = 0; i <= LINE_SETTLE_US / LINE_PERIOD_US + LINE_REACQUIRE_SAMPLES; ++i)
            mapOut = mapTick(centerDigital);
        assert(!mapOut.fault && mapOut.state == FollowState::Tracking);

        LineFollower launchTimeout;
        launchTimeout.enableStartLaunch();
        lNow = 0;
        lOut = {};
        for (unsigned i = 0; i < (LINE_START_LAUNCH_LIMIT_US / LINE_PERIOD_US) + 5 && !lOut.fault; ++i) {
            lNow += LINE_PERIOD_US;
            lOut = launchTimeout.update(blank, hrcSettings, lNow, LINE_PERIOD_US);
        }
        assert(lOut.fault && std::string(lOut.fault) == "START_LINE_NOT_FOUND");

        // 3.5 mm FINISH border (11111, 01111, 11100) after Stage 3 approach does not derail Finish Box entry
        for (const auto& borderSample : {digitalSample({1,1,1,1,1}), digitalSample({0,1,1,1,1}), digitalSample({1,1,1,0,0})}) {
            LineFollower boxBorder;
            bNow = 0;
            runFullCourse(boxBorder, bNow);
            for (int i = 0; i < 3; ++i) {
                bNow += LINE_PERIOD_US;
                bOut = boxBorder.update(borderSample, hrcSettings, bNow, LINE_PERIOD_US);
                assert(!bOut.fault && bOut.state == FollowState::Tracking &&
                       bOut.left > 0 && bOut.right > 0 &&
                       std::abs(bOut.left - bOut.right) <= 2 * std::abs(hrcSettings.trim) + 2);
            }
            bOut = {};
            for (unsigned i = 0; i < (LINE_FINISH_BOX_BLANK_US / LINE_PERIOD_US) + 5 && !bOut.fault; ++i) {
                bNow += LINE_PERIOD_US;
                bOut = boxBorder.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
            }
            assert(bOut.fault && std::string(bOut.fault) == "FINISH_BOX");
        }

        // Far-edge safety: after >= 220 ms inside the FINISH box, hitting the far 3.5 mm border stops immediately
        LineFollower boxFarEdge;
        bNow = 0;
        runFullCourse(boxFarEdge, bNow);
        for (int i = 0; i < 45; ++i) {
            bNow += LINE_PERIOD_US;
            bOut = boxFarEdge.update(blank, hrcSettings, bNow, LINE_PERIOD_US);
            assert(!bOut.fault);
        }
        bNow += LINE_PERIOD_US;
        bOut = boxFarEdge.update(digitalSample({1,1,1,1,1}), hrcSettings, bNow, LINE_PERIOD_US);
        assert(bOut.fault && std::string(bOut.fault) == "FINISH_BOX");

        // 13. Symmetric Pivot Turn scaling with PIVOT= (95 vs 140)
        for (const int pivotVal : {95, 140}) {
            auto pSettings = settings; // ideal zero-deadband motor
            pSettings.speed = 170;
            pSettings.pivotSpeed = pivotVal;
            LineFollower leftPivotFollow, rightPivotFollow;
            unsigned pTime = 0;
            FollowOutput lRes, rRes;
            pTime += LINE_PERIOD_US;
            leftPivotFollow.update(digitalSample({1,0,0,0,0}), pSettings, pTime, LINE_PERIOD_US);
            rightPivotFollow.update(digitalSample({0,0,0,0,1}), pSettings, pTime, LINE_PERIOD_US);
            for (int i = 0; i < 3; ++i) {
                pTime += LINE_PERIOD_US;
                lRes = leftPivotFollow.update(blank, pSettings, pTime, LINE_PERIOD_US);
                rRes = rightPivotFollow.update(blank, pSettings, pTime, LINE_PERIOD_US);
            }
            assert(lRes.state == FollowState::Search && rRes.state == FollowState::Search);
            assert(lRes.left == -pivotVal && lRes.right == pivotVal);
            assert(rRes.left == pivotVal && rRes.right == -pivotVal);
        }

        // 14. Speed-bump slowdown: 3 transverse 11111 pulses trigger BUMP slowdown without faulting,
        // expire after LINE_BUMP_HOLD_US, while prolonged 11111 still faults with LINE_AMBIGUOUS.
        auto bumpSettings = hrcSettings;
        bumpSettings.speed = 170;
        bumpSettings.bumpSpeed = 105;
        bumpSettings.trim = 0;
        LineFollower bumpFollow;
        unsigned bumpNow = 0;
        const auto bumpTick = [&](const LineObservation& obs) {
            bumpNow += LINE_PERIOD_US;
            return bumpFollow.update(obs, bumpSettings, bumpNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 70; ++i) result = bumpTick(centerDigital); // 350 ms straight (> boost delay)
        assert(!result.fault && !result.bumpActive && result.base > 150.0f);
        for (int bump = 0; bump < 3; ++bump) {
            for (int i = 0; i < 5; ++i) { // 25 ms bump pulse (< LINE_BUMP_CROSS_US)
                result = bumpTick(digitalSample({1,1,1,1,1}));
                assert(!result.fault && result.bumpActive && result.left == result.right && result.left > 0);
            }
            for (int i = 0; i < 40; ++i) { // 200 ms between bumps
                result = bumpTick(centerDigital);
                assert(!result.fault && result.bumpActive);
            }
            assert(result.base <= bumpSettings.bumpSpeed + 0.5f && result.left <= bumpSettings.bumpSpeed);
        }
        for (unsigned i = 0; i <= LINE_BUMP_HOLD_US / LINE_PERIOD_US + 5; ++i) {
            result = bumpTick(centerDigital);
        }
        assert(!result.fault && !result.bumpActive && result.base > bumpSettings.bumpSpeed + 10.0f);
        for (unsigned i = 0; i < (LINE_BUMP_CROSS_US + LINE_AMBIGUITY_LIMIT_US) / LINE_PERIOD_US + 5 && !result.fault; ++i) {
            result = bumpTick(digitalSample({1,1,1,1,1}));
        }
        assert(result.fault && std::string(result.fault) == "LINE_AMBIGUOUS");

        // 15. Gear-teeth auto-recognition: alternating sharp edges activate gearActive and cap lobe speed,
        // then >= LINE_GEAR_EXIT_STRAIGHT_US on center straight clears gearActive.
        auto gearSettings = hrcSettings;
        gearSettings.speed = 170;
        gearSettings.pivotSpeed = 130;
        gearSettings.trim = 0;
        LineFollower gearFollow;
        unsigned gearNow = 0;
        const auto gearTick = [&](const LineObservation& obs) {
            gearNow += LINE_PERIOD_US;
            return gearFollow.update(obs, gearSettings, gearNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 10; ++i) result = gearTick(digitalSample({1,0,0,0,0}));
        assert(!result.gearActive);
        for (int i = 0; i < 10; ++i) result = gearTick(digitalSample({0,0,0,0,1}));
        for (int i = 0; i < 10; ++i) result = gearTick(digitalSample({1,0,0,0,0}));
        assert(!result.fault && result.gearActive);
        for (int i = 0; i < 10; ++i) result = gearTick(digitalSample({0,0,0,1,0}));
        assert(result.gearActive && result.base <= std::max(85.0f, gearSettings.pivotSpeed * 0.85f) + 0.5f);
        for (unsigned i = 0; i <= LINE_GEAR_EXIT_STRAIGHT_US / LINE_PERIOD_US + 15; ++i) {
            result = gearTick(centerDigital);
        }
        assert(!result.fault && !result.gearActive && result.base > 120.0f);

        // 16. 3-bump Finish Box arming: after 3 distinct speed bumps + clean approach,
        // crossing a 3.5 mm border and entering white Finish Box stops cleanly with FINISH_BOX.
        LineFollower bumpFinish;
        unsigned bfNow = 0;
        const auto bfTick = [&](const LineObservation& obs) {
            bfNow += LINE_PERIOD_US;
            return bumpFinish.update(obs, bumpSettings, bfNow, LINE_PERIOD_US);
        };
        for (int i = 0; i < 60; ++i) bfTick(centerDigital);
        for (int b = 0; b < 3; ++b) {
            for (int i = 0; i < 5; ++i) bfTick(digitalSample({1,1,1,1,1}));
            for (int i = 0; i < 40; ++i) bfTick(centerDigital);
        }
        for (int i = 0; i < 2; ++i) {
            result = bfTick(digitalSample({1,1,1,1,1}));
            assert(!result.fault && result.state == FollowState::Tracking && result.left > 0 && result.right > 0);
        }
        result = {};
        for (unsigned i = 0; i < (LINE_FINISH_BOX_BLANK_US / LINE_PERIOD_US) + 5 && !result.fault; ++i) {
            result = bfTick(blank);
        }
        assert(result.fault && std::string(result.fault) == "FINISH_BOX");
    }
}

void setPattern(const std::string& bits) {
    for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
        const bool high = INVERT_LINE_SENSOR ? bits[i] != '1' : bits[i] == '1';
        rawInputs[SENSOR_PINS[i]] = SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO ?
                                   (high ? SENSOR_ADC_MAX : 0) : (high ? HIGH : LOW);
    }
}
void step(unsigned long milliseconds = CONTROL_PERIOD_MS) { nowMs += milliseconds; loop(); }
constexpr auto FOLLOW_MS = LINE_PERIOD_US / 1000;
void followTick() { step(FOLLOW_MS); }
void warmup() {
    for (unsigned int i = 0; i < LINE_START_VALID_SAMPLES; ++i) {
        if (modesStatus().mode == RobotMode::LINE_FOLLOW) followTick();
        else step();
    }
}
void applyCalibration() {
    if (SENSOR_INPUT_MODE != SensorInputMode::ANALOG_AO) return;
    const std::string low = "0,0,0,0,0", high = "4095,4095,4095,4095,4095";
    const auto& white = INVERT_LINE_SENSOR ? high : low;
    const auto& black = INVERT_LINE_SENSOR ? low : high;
    send("CAL=" + white + "/" + black + "/" + white + "\n");
    assert(lineCalibrationApplied());
}

void startFollow() {
    setPattern("00100");
    send("MODE LINE_FOLLOW\n");
    expectStopped();
    assert(!modesStatus().armed);
    warmup(); // A valid line alone must never authorize motion.
    send("RUN\n");
    assert(!modesStatus().running && !modesStatus().armed);
    expectStopped();
    send("ARM\n");
    assert(modesStatus().armed);
    warmup();
    send("RUN\n");
    if (!modesStatus().running) std::cerr << "RUN unexpectedly blocked at ms=" << nowMs << "\n" << Serial.output;
    assert(modesStatus().running);
    expectStopped(); // RUN itself must not issue a wheel command.
    for (int i = 0; i < 22; ++i) followTick();
    expectSpeeds(tuningParameters().speed + tuningParameters().trim,
                 tuningParameters().speed - tuningParameters().trim);
}

void runSystemChecks(const std::string& scenario) {
    expectStopped();
    if (scenario == "system-default-line") {
        assert(modesStatus().mode == RobotMode::LINE_FOLLOW && !modesStatus().armed);
        assert(lineCalibrationApplied());
        warmup();
        send("GO\n"); expectStopped();
        assert(!modesStatus().running);
        send("ARM\n"); warmup(); send("GO\n");
        assert(modesStatus().running); expectStopped();
        Serial.output.clear();
        for (int i = 0; i < 8; ++i) followTick();
        assert(modesStatus().leftCommand > 0 && modesStatus().rightCommand > 0);
        assert(Serial.output.find("LINE T_US=") == std::string::npos);
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) rawInputs[SENSOR_PINS[i]] = SENSOR_ANALOG_THRESHOLDS[i];
        followTick();
        assert(modesStatus().sensors.allActive && modesStatus().running);
        assert(modesStatus().leftCommand != 0 || modesStatus().rightCommand != 0);
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) {
            rawInputs[SENSOR_PINS[i]] = lineCalibration().blackThreshold(i);
        }
        followTick(); expectStopped();
        for (unsigned i = 0; i < LINE_AMBIGUITY_LIMIT_US / LINE_PERIOD_US; ++i) followTick();
        assert(!modesStatus().running && !modesStatus().armed);
        assert(std::string(modesStatus().stopReason) == "LINE_AMBIGUOUS");
        return;
    }
    if (scenario == "system-right-line") {
        setPattern("00000");
        send("MODE RIGHT_LINE\nARM\n"); warmup(); send("GO\n");
        assert(!modesStatus().armed && !modesStatus().running);
        expectStopped();
        setPattern("00100"); warmup(); send("GO\n");
        assert(!modesStatus().running); expectStopped();

        const auto startRightLine = [] {
            setPattern("00100"); send("ARM\n"); warmup(); send("GO\n");
            assert(modesStatus().running);
            expectStopped();
            step(); expectSpeeds(0, RIGHT_LINE_TEST_PWM);
        };
        startRightLine();
        const std::array<int, SENSOR_COUNT> shifted{{282, 289, 332, 300, 327}};
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) rawInputs[SENSOR_PINS[i]] = shifted[i];
        step(); expectSpeeds(0, RIGHT_LINE_TEST_PWM);
        const std::array<int, SENSOR_COUNT> wideLine{{256, 272, 321, 501, 1841}};
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) rawInputs[SENSOR_PINS[i]] = wideLine[i];
        step(); expectSpeeds(0, RIGHT_LINE_TEST_PWM);
        const std::array<int, SENSOR_COUNT> shiftedBackground{{277, 299, 304, 310, 330}};
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) rawInputs[SENSOR_PINS[i]] = shiftedBackground[i];
        step();
        assert(!modesStatus().armed && !modesStatus().running);
        assert(std::string(modesStatus().stopReason) == "RIGHT_LINE_LOST");
        expectStopped();
        setPattern("00100"); warmup(); expectStopped();

        startRightLine();
        for (unsigned long elapsed = CONTROL_PERIOD_MS; elapsed < RIGHT_LINE_TEST_MAX_RUN_MS;
             elapsed += CONTROL_PERIOD_MS) {
            if (elapsed == 1000) send("GO\n");
            step();
        }
        assert(!modesStatus().armed && !modesStatus().running);
        assert(std::string(modesStatus().stopReason) == "RUN_TIMEOUT");
        expectStopped();
        return;
    }
    if (scenario == "system-tuning") {
        setPattern("00100");
        send("MODE LINE_FOLLOW\nARM\n"); warmup(); send("GO\n");
        assert(!modesStatus().running && !lineCalibrationApplied());
        expectStopped();
        send("CAL=200,200,200,200,200/201,201,201,201,201/200,200,200,200,200\n");
        assert(!lineCalibrationApplied());
        send("CAL=651,602,627,620,2552/801,598,592,619,2704\n"); // Low contrast at the 2 mm test height.
        assert(!lineCalibrationApplied());
        send("CAL=300,200,2000,200,200/1500,1500,999,1500,1500\n");
        assert(lineCalibrationApplied());
        assert(lineCalibration().floor[0] == 450 && lineCalibration().floor[2] == 1875);
        assert(lineCalibration().blackThreshold(2) == 1499);
        send("MODE SENSOR_TEST\n");
        for (std::size_t i = 0; i < SENSOR_COUNT; ++i) rawInputs[SENSOR_PINS[i]] = lineCalibration().white[i];
        rawInputs[SENSOR_PINS[2]] = 1500;
        step(180);
        assert(Serial.output.find("POL:++-++ | BIN:00000") != std::string::npos);
        rawInputs[SENSOR_PINS[2]] = 1499;
        step(180);
        assert(Serial.output.find("POL:++-++ | BIN:00100") != std::string::npos);
        expectStopped();
        rawInputs[SENSOR_PINS[2]] = 999;
        send("MODE LINE_FOLLOW\nARM\n"); warmup(); send("GO\n");
        assert(modesStatus().running);
        for (int i = 0; i < 8; ++i) followTick();
        assert(modesStatus().leftCommand > 0 && modesStatus().rightCommand > 0);
        send("DISARM\n"); expectStopped();
        applyCalibration();
        send("KP=20\nKD=0\nSPD=75\nTRIM=3\nX=-2,-1,0,1,2\nFF=35,30,33,30/25,25,25,25\nLIMIT=700\n");
        startFollow();
        send("KP=40\nSPD=120\nTRIM=31\nSAVE\n");
        assert(tuningParameters().speed == 75 && tuningParameters().kp == 20 && tuningParameters().trim == 3);
        assert(Serial.output.find("ERR STOP before changing settings") != std::string::npos);
        assert(Serial.output.find("ERR STOP before SAVE") != std::string::npos);
        assert(Serial.output.find("LINE_CFG FW=") != std::string::npos);
        assert(Serial.output.find("LINE_CAL INVERT=") != std::string::npos);
        send("STOP\n"); expectStopped();
        send("SPD=50\nPIVOT=120\nBUMP=95\nTRIM=0\nKP=nan\nKD=-1\nPIVOT=0\nBUMP=999\nGET\nCAL?\n");
        assert(tuningParameters().speed == 50 && tuningParameters().pivotSpeed == 120 &&
               tuningParameters().bumpSpeed == 95 && tuningParameters().kp == 20 && tuningParameters().kd == 0);
        assert(Serial.output.find("KP=20 KI=") != std::string::npos &&
               Serial.output.find("KD=0 SPD=50 MAX=") != std::string::npos &&
               Serial.output.find("PIVOT=120 BUMP=95") != std::string::npos);
        startFollow();
        send("PIVOT=140\nBUMP=80\n");
        assert(tuningParameters().pivotSpeed == 120 && tuningParameters().bumpSpeed == 95);
        send("!\n"); expectStopped();
        return;
    }
    if (scenario == "system-gates") {
        send("MODE LINE_FOLLOW\nARM\n"); warmup(); send("RUN\n");
        assert(!modesStatus().running);
        expectStopped();
        if (sensorsIsReady()) {
            assert(modesStatus().sensors.rawAvailable);
            if (!SENSOR_CALIBRATION_CONFIRMED) assert(!modesStatus().sensors.valid);
        }
        return;
    }
    if (scenario == "system-auto-line") {
        assert(AUTO_LINE_MODE && lineCalibrationApplied());
        const auto& robot = modesStatus();
        const auto runUntil = [&robot](bool running, int limit) {
            for (int i = 0; i < limit && robot.running != running; ++i) followTick();
            assert(robot.running == running);
        };
        const auto staysStopped = [&robot](int ticks) {
            for (int i = 0; i < ticks; ++i) { followTick(); assert(!robot.running); expectStopped(); }
        };
        // Line under the robot at power-on: nothing moves during the start delay.
        for (unsigned long t = FOLLOW_MS; t < AUTO_LINE_START_DELAY_MS; t += FOLLOW_MS) {
            followTick(); expectStopped(); assert(!robot.armed && modesCountdownActive());
        }
        runUntil(true, AUTO_LINE_DETECT_SAMPLES + 10);
        assert(robot.armed && robot.mode == RobotMode::LINE_FOLLOW && modesAutoLineActive());
        for (int i = 0; i < 22; ++i) followTick();
        expectSpeeds(tuningParameters().speed, tuningParameters().speed); // Wheels follow the line.
        setPattern("00010"); for (int i = 0; i < 12; ++i) followTick();
        assert(robot.running && robot.leftCommand > robot.rightCommand); // Line right -> turn right.
        setPattern("00100"); for (int i = 0; i < 12; ++i) followTick();
        // Line lost: stop, then wait; the line seen again starts the robot again.
        Serial.output.clear();
        setPattern("00000"); runUntil(false, static_cast<int>(LINE_LOSS_LIMIT_US / LINE_PERIOD_US) + 30);
        assert(Serial.output.find("LINE_STOP REASON=LINE_LOST_TIMEOUT") != std::string::npos);
        staysStopped(50);
        assert(robot.armed && modesAutoLineActive());
        setPattern("00100"); runUntil(true, AUTO_LINE_DETECT_SAMPLES + 10);
        // All five eyes black (also what a lifted robot reads): stop and never restart.
        Serial.output.clear();
        setPattern("11111"); runUntil(false, 20);
        assert(Serial.output.find("LINE_STOP REASON=LINE_AMBIGUOUS") != std::string::npos);
        staysStopped(100);
        // BOOT press stops and turns auto off, even with a line present afterwards.
        setPattern("00100"); runUntil(true, AUTO_LINE_DETECT_SAMPLES + 10);
        rawInputs[BOOT_START_BUTTON_PIN] = LOW; followTick();
        assert(!robot.running && !modesAutoLineActive()); expectStopped();
        step(MODE_BUTTON_DEBOUNCE_MS);
        rawInputs[BOOT_START_BUTTON_PIN] = HIGH; followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        staysStopped(100);
        // BOOT press+release turns it on again after the countdown.
        rawInputs[BOOT_START_BUTTON_PIN] = LOW; followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        rawInputs[BOOT_START_BUTTON_PIN] = HIGH; followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        assert(modesCountdownActive() && !robot.running);
        runUntil(true, BOOT_START_COUNTDOWN_MS / FOLLOW_MS + AUTO_LINE_DETECT_SAMPLES + 10);
        // Serial input hands control to the operator: STOP is final.
        send("STOP\n"); expectStopped(); staysStopped(100);
        assert(!modesAutoLineActive());
        send("AUTO\n");
        runUntil(true, BOOT_START_COUNTDOWN_MS / FOLLOW_MS + AUTO_LINE_DETECT_SAMPLES + 10);
        // A sensor fault is never restarted automatically.
        rawInputs[SENSOR_PINS[0]] = 5000; followTick();
        assert(!robot.running && std::string(robot.stopReason) == "SENSOR_FAULT"); expectStopped();
        setPattern("00100"); staysStopped(100);
        assert(!modesAutoLineActive() && !robot.armed);
        return;
    }
    if (scenario == "system-power-on-launch") {
        assert(POWER_ON_LAUNCH_ENABLED && !AUTO_LINE_MODE && SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO);
        const auto& robot = modesStatus();
        // Case 1: Power on in white START box -> 2s countdown -> advances up to 1s -> stops if no line found
        setPattern("00000");
        for (unsigned long t = FOLLOW_MS; t < POWER_ON_LAUNCH_DELAY_MS; t += FOLLOW_MS) {
            followTick(); expectStopped(); assert(!robot.armed && modesCountdownActive());
        }
        followTick();
        assert(!modesCountdownActive() && robot.armed && robot.running); expectStopped();
        for (int i = 0; i < 8; ++i) followTick();
        assert(robot.running && robot.leftCommand > 0 && robot.rightCommand > 0);
        for (unsigned i = 0; i < (LINE_START_LAUNCH_LIMIT_US / LINE_PERIOD_US) + 5 && robot.running; ++i) {
            followTick();
        }
        assert(!robot.running && !robot.armed && std::string(robot.stopReason) == "START_LINE_NOT_FOUND");
        for (int i = 0; i < 40; ++i) { followTick(); expectStopped(); }

        // Case 2: Power on in white START box -> 2s countdown -> crosses 3.5 mm border -> finds line within 1s -> tracks!
        modesInit(nowMs);
        setPattern("00000");
        for (unsigned long t = 0; t < POWER_ON_LAUNCH_DELAY_MS; t += FOLLOW_MS) followTick();
        assert(robot.running && robot.armed);
        for (int i = 0; i < 20; ++i) followTick();
        assert(robot.running && robot.leftCommand > 0 && robot.rightCommand > 0);
        setPattern("11111"); followTick(); followTick();
        assert(robot.running);
        setPattern("00100");
        for (int i = 0; i < 10; ++i) followTick();
        assert(robot.running && robot.leftCommand > 0 && robot.rightCommand > 0);

        // Case 3: Pressing BOOT during the 2s power-on countdown cancels it cleanly
        modesInit(nowMs);
        for (unsigned long t = 0; t < 500; t += FOLLOW_MS) followTick();
        assert(modesCountdownActive());
        rawInputs[BOOT_START_BUTTON_PIN] = LOW; followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        rawInputs[BOOT_START_BUTTON_PIN] = HIGH; followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        assert(!modesCountdownActive() && !robot.running && !robot.armed);
        for (unsigned long t = 0; t < POWER_ON_LAUNCH_DELAY_MS + 500; t += FOLLOW_MS) {
            followTick(); expectStopped(); assert(!robot.running);
        }
        return;
    }
    if (scenario == "system-button" || scenario == "system-held-button") {
        assert(MODE_BUTTON_ENABLED);
        send("MODE MOTOR_TEST\n");
        if (scenario == "system-held-button") {
            step(MODE_BUTTON_DEBOUNCE_MS + 1);
            assert(modesStatus().mode == RobotMode::MOTOR_TEST);
            rawInputs[MODE_BUTTON_PIN] = HIGH;
            step(); step(MODE_BUTTON_DEBOUNCE_MS);
        }
        sendArmed("LEFT 30\n"); expectSpeeds(30, 0);
        rawInputs[MODE_BUTTON_PIN] = LOW; step(1);
        rawInputs[MODE_BUTTON_PIN] = HIGH; step(1); // bounce
        rawInputs[MODE_BUTTON_PIN] = LOW; step(1);
        assert(modesStatus().mode == RobotMode::MOTOR_TEST);
        step(MODE_BUTTON_DEBOUNCE_MS);
        assert(modesStatus().mode == RobotMode::SENSOR_TEST);
        assert(!modesStatus().armed);
        expectStopped();
        step(100); assert(modesStatus().mode == RobotMode::SENSOR_TEST);
        rawInputs[MODE_BUTTON_PIN] = HIGH; step(); step(MODE_BUTTON_DEBOUNCE_MS);
        rawInputs[MODE_BUTTON_PIN] = LOW; step(); step(MODE_BUTTON_DEBOUNCE_MS);
        assert(modesStatus().mode == RobotMode::LINE_FOLLOW && !modesStatus().running);
        expectStopped();
        return;
    }
    applyCalibration();
    startFollow();
    const auto checkSteer = [](const char* bits, int direction) {
        setPattern(bits);
        for (int i = 0; i < 12; ++i) followTick();
        const auto& robot = modesStatus();
        assert(robot.running && direction * (robot.leftCommand - robot.rightCommand) > 0);
        expectSpeeds(robot.leftCommand, robot.rightCommand);
    };
    const int rightSign = INVERT_PID_ERROR ? -1 : 1;
    checkSteer("00010", rightSign);
    checkSteer("01000", -rightSign);
    const auto checkSharpTurn = [&](const char* bits, int direction) {
        startFollow();
        checkSteer(bits, direction);
        const auto& robot = modesStatus();
        assert(robot.leftCommand * robot.rightCommand < 0);
        if (direction < 0) {
            assert(robot.leftCommand < 0 && robot.leftCommand >= -LINE_REVERSE_PWM_LIMIT && robot.rightCommand > 0);
        } else {
            assert(robot.leftCommand > 0 && robot.rightCommand < 0 && robot.rightCommand >= -LINE_REVERSE_PWM_LIMIT);
        }
    };
    checkSharpTurn("00001", rightSign);
    checkSharpTurn("10000", -rightSign);
    send("MODE SENSOR_TEST\n"); expectStopped();
    send("ARM\nRUN\nLEFT 30\n"); expectStopped();
    assert(!modesStatus().armed && !modesStatus().running && modesStatus().mode == RobotMode::SENSOR_TEST);
    for (const std::string bits : {"00000", "10000", "01000", "00100", "00010",
                                  "00001", "01100", "11111", "00000"}) {
        setPattern(bits);
        Serial.output.clear();
        step(179); assert(Serial.output.empty());
        step(1);
        if (SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO) {
            assert(Serial.output.find("RAW:[") == 0 && Serial.output.find(" | THR:[") != std::string::npos);
        } else {
            assert(Serial.output.find("DIG:[") == 0);
        }
        const char* classification = SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO ? "PROFILE" : "UNVERIFIED";
        assert(Serial.output.find(" | BIN:" + bits + " | ACT:" +
                                  std::to_string(std::count(bits.begin(), bits.end(), '1')) +
                                  "/5 | CLASS:" + classification) != std::string::npos);
        expectStopped();
    }

    for (const std::string bits : {"00000", "11111", "10001", "01010"}) {
        startFollow();
        Serial.output.clear();
        setPattern(bits); followTick();
        const bool missing = bits == "00000";
        const unsigned limit = (missing ? LINE_LOSS_LIMIT_US : LINE_AMBIGUITY_LIMIT_US) / LINE_PERIOD_US;
        expectStopped(); // No trusted side from the centered run, or an ambiguous frame.
        for (unsigned elapsed = 1; elapsed < limit; ++elapsed) {
            followTick(); assert(modesStatus().running);
            expectStopped();
        }
        followTick();
        assert(!modesStatus().running && !modesStatus().armed);
        expectStopped();
        assert(std::string(modesStatus().stopReason) == (missing ? "LINE_LOST_TIMEOUT" : "LINE_AMBIGUOUS"));
        assert(Serial.output.find("LINE_STATS FW=") != std::string::npos);
        assert(Serial.output.find(missing ? "ZERO_EP=1" : "ZERO_EP=0") != std::string::npos);
        assert(Serial.output.find(missing ? ("MAX_ZERO_US=" + std::to_string(LINE_LOSS_LIMIT_US)) : "MAX_ZERO_US=0") != std::string::npos);
        assert(Serial.output.find("LINE_TIMING N=") != std::string::npos);
        assert(Serial.output.find("BITS=" + bits + " RAW_OK=1") != std::string::npos);
        setPattern("00100"); warmup();
        assert(!modesStatus().running); expectStopped();
    }
    // Recent two-frame directions survive crossing the center before losing the line.
    for (const int direction : {-1, 1}) {
        startFollow();
        setPattern(direction < 0 ? "01000" : "00010"); followTick(); followTick();
        setPattern("00100"); followTick();
        setPattern("00000"); for (unsigned i = 0; i < (LINE_DO_CENTER_GAP_BRIDGE_US / LINE_PERIOD_US) + 3; ++i) followTick();
        const int search = std::min(tuningParameters().pivotSpeed, LINE_SEARCH_PWM_LIMIT);
        if (direction * rightSign < 0) expectSpeeds(-search, search);
        else expectSpeeds(search, -search);
        setPattern("00100"); followTick();
        expectStopped();
        for (unsigned i = 1; i < LINE_REACQUIRE_SAMPLES + 22; ++i) followTick();
        assert(modesStatus().running && modesStatus().error == 0);
        send("STOP\n"); expectStopped();
        assert(Serial.output.find("RECOVERIES=1") != std::string::npos);
    }
    startFollow();
    rawInputs[SENSOR_PINS[0]] = SENSOR_INPUT_MODE == SensorInputMode::ANALOG_AO ? 5000 : 2;
    followTick(); assert(!modesStatus().running); expectStopped();
    assert(std::string(modesStatus().stopReason) == "SENSOR_FAULT");
    startFollow(); step(LINE_STALE_US / 1000);
    assert(std::string(modesStatus().stopReason) == "STALE_CONTROL"); expectStopped();
    nowMs = (1ULL << 32) / 1000 - 100;
    send("TRACE=1\n");
    startFollow(); // Cross the 32-bit micros rollover.
    assert(modesStatus().running);
    Serial.txAvailable = 0;
    for (int i = 0; i < 8; ++i) followTick();
    assert(modesStatus().running);
    send("!"); expectStopped();
    assert(!modesStatus().armed && Serial.output.rfind("TX_DROP=0") != Serial.output.rfind("TX_DROP="));
    Serial.txAvailable = 1024;
    send("\nTRACE=0\nLIMIT=500\n");
    startFollow();
    while (modesStatus().running) { send("RUN\n"); followTick(); }
    assert(std::string(modesStatus().stopReason) == "RUN_TIMEOUT"); expectStopped();
    startFollow(); send("DISARM\n"); expectStopped();
    warmup(); send("RUN\n");
    assert(!modesStatus().running && !modesStatus().armed);

    if (BOOT_START_BUTTON_ENABLED) {
        const auto pressBoot = [] {
            rawInputs[BOOT_START_BUTTON_PIN] = LOW;
            followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        };
        const auto releaseBoot = [] {
            rawInputs[BOOT_START_BUTTON_PIN] = HIGH;
            followTick(); step(MODE_BUTTON_DEBOUNCE_MS);
        };
        pressBoot(); releaseBoot();
        assert(modesCountdownActive() && modesStatus().armed && !modesStatus().running);
        send("STOP\n"); expectStopped();
        step(BOOT_START_COUNTDOWN_MS);
        assert(!modesCountdownActive() && !modesStatus().running);
        setPattern("00000");
        pressBoot(); releaseBoot();
        assert(modesCountdownActive());
        if (SENSOR_INPUT_MODE == SensorInputMode::DIGITAL_DO) {
            send("LIMIT=5000\n");
            for (unsigned t = 0; t < BOOT_START_COUNTDOWN_MS / FOLLOW_MS; ++t) followTick();
            assert(!modesCountdownActive() && modesStatus().running); expectStopped();
            for (int i = 0; i < 8; ++i) followTick();
            assert(modesStatus().running && modesStatus().leftCommand > 0 && modesStatus().rightCommand > 0);
            while (modesStatus().running) followTick();
            assert(!modesStatus().running && !modesStatus().armed &&
                   std::string(modesStatus().stopReason) == "START_LINE_NOT_FOUND");
            pressBoot(); releaseBoot();
            for (unsigned t = 0; t < BOOT_START_COUNTDOWN_MS / FOLLOW_MS; ++t) followTick();
            assert(modesStatus().running);
            setPattern("11111"); followTick(); followTick();
            assert(modesStatus().running);
            setPattern("00100");
            for (int i = 0; i < 8; ++i) followTick();
            assert(modesStatus().running && modesStatus().leftCommand > 0 && modesStatus().rightCommand > 0);
            send("DISARM\n"); expectStopped();
        } else {
            step(BOOT_START_COUNTDOWN_MS);
            assert(!modesStatus().running && !modesStatus().armed); expectStopped();
        }
        setPattern("00100");
        pressBoot(); releaseBoot();
        for (unsigned t = 0; t < BOOT_START_COUNTDOWN_MS / FOLLOW_MS; ++t) followTick();
        assert(!modesCountdownActive() && modesStatus().running); expectStopped();
        for (int i = 0; i < 8; ++i) followTick();
        rawInputs[BOOT_START_BUTTON_PIN] = LOW; followTick();
        expectStopped();
        assert(std::string(modesStatus().stopReason) == "BOOT_STOP");
        releaseBoot();
        assert(!modesCountdownActive() && !modesStatus().running && !modesStatus().armed);
    }
    send("MODE MOTOR_TEST\nARM\nRIGHT -30\n"); expectSpeeds(0, -30);
    send("MODE SENSOR_TEST\n"); expectStopped();
}

void runArmingChecks() {
    assert(motorIsReady() && !modesStatus().armed && !modesStatus().running);
    send("MODE MOTOR_TEST\n");
    send("LEFT 50\nRIGHT 50\nBOTH 50\nSET 100 60\nRUN\n");
    expectStopped();
    assert(!modesStatus().armed);

    send("ARM\n"); assert(modesStatus().armed); expectStopped();
    send("LEFT 50\n"); expectSpeeds(50, 0);
    send("RIGHT 50\n"); expectSpeeds(0, 50);
    send("BOTH 50\n"); expectSpeeds(50, 50);
    send("SET 100 60\n"); expectSpeeds(100, 60);
    send("LEFT -50\n"); expectSpeeds(-50, 0);
    send("RIGHT -50\n"); expectSpeeds(0, -50);
    send("BOTH -50\n"); expectSpeeds(-50, -50);
    send("SET -50 50\n"); expectSpeeds(-50, 50);
    send("STOP\n"); expectStopped(); assert(modesStatus().armed);
    send("LEFT 30\n"); expectSpeeds(30, 0); // STOP never restarts, but retains authorization.
    send("ARM\n"); expectStopped(); assert(modesStatus().armed); // Re-ARM stops first.
    send("SET 0 30\n"); expectSpeeds(0, 30);
    send("DISARM\n"); expectStopped(); assert(!modesStatus().armed);
    send("BOTH 50\n"); expectStopped(); assert(!modesStatus().armed);

    sendArmed("BOTH 30\n");
    step(MOTOR_TEST_TIMEOUT_MS);
    expectStopped(); assert(!modesStatus().armed);
    send("RIGHT 30\n"); expectStopped();

    const std::string overSpeed = std::to_string(MAX_SPEED + 1);
    const std::string invalid[] = {"ARM extra\n", "SET 30\n", "SET 30 20 extra\n",
        "SET " + overSpeed + " 20\n", "SET 20 -" + overSpeed + "\n", "SET abc 20\n", "SET 30 2.5\n",
        "SET 30 999999999999999999999999\n", "BOTH " + overSpeed + "\n", "STOP extra\n", "DISARM extra\n"};
    for (const auto& bad : invalid) {
        sendArmed("LEFT 30\n");
        send(bad); expectStopped(); assert(!modesStatus().armed);
    }
    sendArmed("BOTH 30\n"); send("!"); expectStopped(); assert(!modesStatus().armed);
    send("ARM\n"); assert(!modesStatus().armed); // Until Enter, discard the interrupted line.
    send("ARM\n"); assert(modesStatus().armed); expectStopped();
    send("SET 0 0\n"); expectStopped();
    send("MODE SENSOR_TEST\n"); expectStopped(); assert(!modesStatus().armed);
    send("ARM\nLEFT 50\n"); expectStopped(); assert(!modesStatus().armed);
    send("MODE LINE_FOLLOW\nRUN\n"); expectStopped(); assert(!modesStatus().armed);
    send("MODE MOTOR_TEST\nARM\nLEFT 30\n"); expectSpeeds(30, 0);
    modesInit(nowMs); expectStopped(); assert(!modesStatus().armed); // Startup-equivalent init.
    send("STATUS\n");
    assert(Serial.output.find("ARMED=0") != std::string::npos);
}
