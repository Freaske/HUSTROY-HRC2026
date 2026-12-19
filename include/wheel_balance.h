#pragma once
#include "config.h"

// Require 80 ms outside a pivot before allowing another full-power pulse.
struct PivotTimer {
    unsigned elapsed = 0, clear = 0;
    void update(bool pivot, unsigned dt) {
        if (pivot) {
            clear = 0;
            if (elapsed < 300000) elapsed += dt;
            return;
        }
        if (clear < 80000) clear += dt;
        if (clear >= 80000) elapsed = 0;
    }
};

// LINE_FOLLOW only. The measured straight pair is 250:40. The right
// wheel provides steering while the loaded left motor stays near full duty.
struct CourseWheels {
    PivotTimer leftTurn, rightTurn;
    void apply(int& left, int& right, float error, bool inverted, unsigned dt,
               int previousLeft, int previousRight) {
        const bool tightLeft = left == LINE_LEFT_INNER_PWM && right > LINE_LEFT_INNER_PWM;
        const bool tightRight = left > LINE_LEFT_INNER_PWM && right <= 0 && error >= 1.4f;
        leftTurn.update(tightLeft, dt);
        rightTurn.update(tightRight, dt);
        if (tightLeft) {
            // Limit the reverse pulse on the mechanically stiff motor.
            left = leftTurn.elapsed <= 80000u ? -MAX_SPEED : 0;
            right = leftTurn.elapsed <= 80000u ? 120 : (leftTurn.elapsed <= 240000u ? 180 : 110);
        } else if (tightRight) {
            left = MAX_SPEED;
            // Do not scale a small reverse request below the running duty.
            // Stop assisting if a stationary edge persists.
            right = rightTurn.elapsed <= 60000u ? -65 :
                    rightTurn.elapsed <= 240000u ? -50 : (right < 0 ? -40 : 0);
        } else if (left > LINE_LEFT_INNER_PWM && right > LINE_LEFT_INNER_PWM) {
            const int diff = right - left;
            const int peak = left > right ? left : right;
            // Preserve low-speed ramps and the parking deceleration.
            constexpr int floor = LINE_FF_SUSTAIN[0] > 0 ? LINE_FF_SUSTAIN[0] : 85;
            const int scale = peak < floor ? peak : floor;
            left = (inverted || diff < 0 ? MAX_SPEED : STRAIGHT_LEFT_PWM) * scale / floor;
            if (diff > 0) {
                right = STRAIGHT_RIGHT_PWM + (diff > 120 ? 60 : (diff + 1) / 2);
            } else {
                right = (right * STRAIGHT_RIGHT_PWM + peak / 2) / peak;
            }
            right = right * scale / floor;
        } else {
            // Preserve explicit stops and single-wheel search commands.
            if (left > LINE_LEFT_INNER_PWM) left = MAX_SPEED;
            if (right < 0) right = -STRAIGHT_RIGHT_PWM;
            else if (right > LINE_LEFT_INNER_PWM) right = STRAIGHT_RIGHT_PWM;
        }
        if (previousLeft * left < 0) left = 0;
        if (previousRight * right < 0) right = 0;
    }
};
