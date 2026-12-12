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

// Official 4000 x 3000 mm HRC 2026 competition track metadata.
constexpr double competitionWidthMm = 4000.0;
constexpr double competitionHeightMm = 3000.0;
constexpr double startFinishBoxMm = 300.0;
constexpr double hairpinRadiusMm = 175.0;
constexpr double invertedZoneLengthMm = 350.0;
constexpr double hexagonPitchMm = 400.0;
constexpr double gearInnerRadiusMm = 231.0;
constexpr double upperLoopRadiusMm = 218.0;
constexpr unsigned speedBumpCount = 3;
constexpr double speedBumpPitchMm = 100.0;
constexpr double speedBumpWidthMm = 300.0;
constexpr double speedBumpThicknessMm = 18.0;

struct StopBranchRule {
    unsigned id;
    int branchDirection; // -1 = dead-end branches left of main route, +1 = branches right
    const char* location;
};

constexpr StopBranchRule stopBranchRules[] = {
    {4, 1, "Mat line dashed arc ~7:30-8 o'clock radial inward spoke"},
    {3, 1, "Mat line dashed arc ~10 o'clock radial inward spoke"},
    {2, -1, "V0 diagonal junction left shortcut"},
    {1, -1, "V2/V1 upper chord left dead-end"},
};
constexpr unsigned stopBranchCount = sizeof(stopBranchRules) / sizeof(stopBranchRules[0]);
}
