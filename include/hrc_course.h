#pragma once
#include <cmath>

// Outer competition route, starting on the outgoing edge of the white box.
// Screen coordinates match the CAD drawing: positive angles turn right.
namespace hrc {
constexpr double pi = 3.141592653589793;
constexpr double wheelTrackMm = 88;
constexpr double sensorAheadMm = 48;
constexpr double mmPerSecondPerPwm = 5.6;
struct Segment {
    double lengthMm; // Zero for an in-place corner.
    double turnRad;
    int subdivisions;
};
inline const double tangentX = std::sqrt(580.0 * 580.0 - 80.0 * 80.0);
inline const double tangentAngle = std::atan2(80.0, tangentX);
constexpr double quarter = pi / 2;
inline const Segment route[] = {
    {600, 0, 1}, {0, quarter, 1}, {1340, 0, 1},
    {80*quarter, quarter, 16}, {250, 0, 1}, {80*quarter, quarter, 16}, {120, 0, 1},
    {80*quarter, -quarter, 16}, {180, 0, 1}, {80*quarter, -quarter, 16}, {120, 0, 1},
    {80*quarter, quarter, 16}, {90, 0, 1}, {80*quarter, -quarter, 16},
    {500*(3*quarter - tangentAngle), 3*quarter - tangentAngle, 48},
    {80*(quarter - tangentAngle), tangentAngle - quarter, 16},
    {1500 - tangentX, 0, 1}, {0, quarter, 1}, {600, 0, 1}
};
constexpr unsigned segmentCount = sizeof(route) / sizeof(route[0]);
}
