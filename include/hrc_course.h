#pragma once
#include <cmath>
#include <cstdint>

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

// =============================================================================
// Lộ trình chuẩn Vòng loại HRC 2026 (sa bàn 4000 x 3000 mm):
// Start (300x300) -> cua R175 -> Đảo màu thẳng (350 mm) -> R175 -> 3 Lục giác (400 mm)
// -> Bánh răng (R18.2..R28.6 / R74.4..R89.2) -> Mất line cung cong -> vòng R218
// -> Chữ HUST (cao 720 mm, ngã 3 đi thẳng + Pivot Turn 90°) -> 3 Gờ giảm tốc -> Finish (300x300)
// =============================================================================
enum class CourseZone : uint8_t {
    Normal = 0,
    Invert,
    Hexagon,
    Gear,
    ArcGap,
    Hust,
    Bumps,
    Finish
};

inline const char* courseZoneName(CourseZone zone) {
    switch (zone) {
        case CourseZone::Invert: return "INVERT";
        case CourseZone::Hexagon: return "HEXAGON";
        case CourseZone::Gear: return "GEAR";
        case CourseZone::ArcGap: return "ARC_GAP";
        case CourseZone::Hust: return "HUST";
        case CourseZone::Bumps: return "BUMPS";
        case CourseZone::Finish: return "FINISH";
        default: return "NORMAL";
    }
}

struct QualSegment {
    double lengthMm;
    double turnRad;
    int subdivisions;
    CourseZone zone;
};

namespace qual2026 {
constexpr double boardWidthMm = 4000.0;
constexpr double boardHeightMm = 3000.0;
constexpr double deg = pi / 180.0;

inline const QualSegment route[] = {
    // 1. Ra khỏi ô Start (300x300) và cua phải R175 xuống đoạn Đảo màu
    {250.0, 0.0, 1, CourseZone::Normal},
    {175.0 * pi, pi, 32, CourseZone::Normal},
    // 2. Đoạn đảo màu thẳng 350 mm
    {350.0, 0.0, 1, CourseZone::Invert},
    // 3. Cua S R175 lên đầu chuỗi Lục giác
    {140.0, 0.0, 1, CourseZone::Normal},
    {175.0 * (120.0 * deg), -120.0 * deg, 24, CourseZone::Normal},
    {260.0, 0.0, 1, CourseZone::Normal},
    {175.0 * (180.0 * deg), 180.0 * deg, 32, CourseZone::Normal},
    {240.0, 0.0, 1, CourseZone::Normal},
    // 4. Chuỗi 3 hình Lục giác (mỗi hình 400 mm, lộ trình ưu tiên nhánh trên)
    {3.0 * 400.0, 0.0, 6, CourseZone::Hexagon},
    {420.0, 0.0, 1, CourseZone::Normal},
    // 5. Cụm Bánh răng nối tiếp theo bản vẽ CAD
    {32.2 * (60.0 * deg), -60.0 * deg, 18, CourseZone::Gear},
    {85.3 * (120.0 * deg), 120.0 * deg, 28, CourseZone::Gear},
    {18.2 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {77.4 * (150.0 * deg), 150.0 * deg, 36, CourseZone::Gear},
    {24.1 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {82.1 * (150.0 * deg), 150.0 * deg, 36, CourseZone::Gear},
    {19.8 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {83.7 * (150.0 * deg), 150.0 * deg, 36, CourseZone::Gear},
    {22.9 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {89.2 * (150.0 * deg), 150.0 * deg, 36, CourseZone::Gear},
    {22.1 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {74.4 * (160.0 * deg), 160.0 * deg, 36, CourseZone::Gear},
    {28.6 * (80.0 * deg), -80.0 * deg, 24, CourseZone::Gear},
    {82.3 * (150.0 * deg), 150.0 * deg, 36, CourseZone::Gear},
    {47.0 * (75.0 * deg), -75.0 * deg, 24, CourseZone::Gear},
    {81.0 * (140.0 * deg), 140.0 * deg, 32, CourseZone::Gear},
    {58.0 * (70.0 * deg), -70.0 * deg, 20, CourseZone::Gear},
    {32.0 * (60.0 * deg), -60.0 * deg, 18, CourseZone::Gear},
    // 6. Mất line trên cung cong (nửa dưới bánh răng)
    {520.0, 75.0 * deg, 24, CourseZone::ArcGap},
    // 7. Lên vòng R218 (qua 2 nhánh cụt STOP) rồi vào đỉnh chữ T
    {950.0, 0.0, 1, CourseZone::Normal},
    {218.0 * (210.0 * deg), -210.0 * deg, 36, CourseZone::Normal},
    {420.0, 0.0, 1, CourseZone::Normal},
    // 8. Chữ HUST (cao 720 mm, nét 144 mm, ngã 3 mặc định đi thẳng + Pivot Turn 90°)
    {1900.0, 0.0, 1, CourseZone::Hust},
    // 9. Trục dọc xuống 3 Gờ giảm tốc (300x18x6 mm, cách 100 mm) và vào ô Finish (300x300)
    {420.0, 0.0, 1, CourseZone::Bumps},
    {300.0, 0.0, 1, CourseZone::Finish},
};

constexpr unsigned segmentCount = sizeof(route) / sizeof(route[0]);

inline double totalLengthMm() {
    double total = 0.0;
    for (unsigned i = 0; i < segmentCount; ++i) total += route[i].lengthMm;
    return total;
}
} // namespace qual2026
}
