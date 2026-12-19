// Direct controller regression tests for the five-eye NodeMCU build.
// c++ -std=c++17 -DCONFIG_IDF_TARGET_ESP32 -Itests/host -Iinclude tests/host/course_turns.cpp src/line_follow.cpp src/pid.cpp -o /tmp/turns && /tmp/turns
#include "line_follow.h"
#include "wheel_balance.h"
#include <cassert>
#include <cstdio>
#include <cstring>

const TuningParameters settings{PID_KP, PID_KI, PID_KD, BASE_SPEED, LINE_PIVOT_PWM,
    LINE_BUMP_PWM, 0, LINE_FF_START, LINE_FF_SUSTAIN, 120000, 10000};

struct Fixture {
    LineFollower follower;
    CourseWheels wheels;
    unsigned now = 0;
    int left = 0, right = 0;
    FollowOutput tick(unsigned mask) {
        SensorFrame frame{};
        frame.rawAvailable = true;
        for (unsigned i = 0; i < 5; ++i) frame.active[i] = mask & (16 >> i);
        auto sample = observeLine(frame, SensorInputMode::DIGITAL_DO, LINE_BENCH_CALIBRATION);
        auto out = follower.update(sample, settings, now += LINE_PERIOD_US, LINE_PERIOD_US);
        if (out.fault) return out;
        wheels.apply(out.left, out.right, out.error, follower.onInvertedStrip(), LINE_PERIOD_US, left, right);
        assert(left * out.left >= 0 && right * out.right >= 0);
        left = out.left;
        right = out.right;
        return out;
    }
};

int main() {
    for (bool box : {false, true}) {
        Fixture base;
        if (box) base.follower.enableStartLaunch();
        else base.follower.enableCourseOnLine();
        for (int i = 0; i < 900; ++i) assert(!base.tick(0b00100).fault);
        assert(base.left == 250 && base.right == 40);
        for (unsigned m = 0; m < 32; ++m) {
            auto t = base;
            auto out = t.tick(m);
            assert(!out.fault && (out.left || out.right));
            assert(out.left >= -255 && out.left <= 255 && out.right >= -255 && out.right <= 255);
        }
        for (unsigned m : {0b11100, 0b11110, 0b00111, 0b01111}) {
            auto t = base;
            bool pivot = false;
            for (int i = 0; i < 45; ++i) {
                auto out = t.tick(m);
                assert(!out.fault && (out.left || out.right));
                if (i < 12) assert(out.left > 0 && out.right > 0);
                if (i < 16) pivot |= (m & 16) ? out.left == -255 && out.right == 120 :
                                                out.left == 255 && out.right == -65;
                if (i > 30 && (m & 16)) assert(out.left == 0 && out.right == 180);
                if (i > 30 && !(m & 16)) assert(out.left == 255 && out.right == -50);
            }
            assert(pivot);
        }
        for (unsigned m : {0b01000, 0b01100}) {
            auto t = base;
            for (int i = 0; i < 80; ++i) {
                auto out = t.tick(m);
                assert(!out.fault && out.left >= 250 && out.right > 40);
            }
        }
        for (unsigned m : {0b10000, 0b11000, 0b00001, 0b00011}) {
            auto t = base;
            for (int i = 0; i < 80; ++i) {
                auto out = t.tick(m);
                assert(!out.fault && (out.left || out.right));
                if (m & 16) assert(out.right >= 110);
                else if (i > 0) assert(out.right <= -40);
            }
            for (int i = 0; i < 50; ++i) {
                auto out = t.tick(4);
                assert(!out.fault && (out.left || out.right));
                if (i > 0) assert(out.left >= 250);
            }
        }
        for (unsigned m : {0b01010, 0b10101}) {
            auto t = base;
            for (int i = 0; i < 16; ++i) {
                auto out = t.tick(m);
                assert(!out.fault && out.left > 0 && out.right > 0);
            }
            auto stop = t.tick(m);
            assert(stop.fault && !std::strcmp(stop.fault, "LINE_AMBIGUOUS"));
        }
        for (unsigned m : {0b10011, 0b11001, 0b11011, 0b10001}) {
            auto t = base;
            for (int i = 0; i < 44; ++i) {
                auto out = t.tick(31);
                assert(!out.fault && out.left > 0 && out.right > 0);
            }
            for (int i = 0; i < 60; ++i) {
                auto out = t.tick(m);
                assert(!out.fault && t.follower.onInvertedStrip() && out.left == 255);
                if (m == 0b11001) assert(out.error > 0 && out.right < 40);
                if (m == 0b10011) assert(out.error < 0 && out.right > 40);
            }
            assert(!t.tick(4).fault && !t.follower.onInvertedStrip());
        }
    }
    puts("PASS: both starts, 32 inputs, pivot timing, ambiguity timeout, inverted strip");
}
