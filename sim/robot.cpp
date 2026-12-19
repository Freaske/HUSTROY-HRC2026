#include <Arduino.h>
#include <driver/gpio.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include "config.h"
#include "hrc_course.h"
#include "motor.h"
#include "modes.h"
#include "tuning.h"
#include "line_follow.h"

void setup();
void loop();

namespace {
constexpr double pi = 3.141592653589793;
double lineWidth = 18;
std::mt19937 randomBits;
double flipRate = 0;
double uniform(double low, double high) {
    return low + (high - low) * (randomBits() / 4294967296.0);
}
constexpr double boxBorderWidth = 3.5; // 0.35 cm START/FINISH box border on HRC2026 CAD.
constexpr double wheelTrack = hrc::wheelTrackMm;
constexpr double sensorAhead = hrc::sensorAheadMm;
constexpr double sensorSpacing = 12;
constexpr double speedPerPwm = hrc::mmPerSecondPerPwm; // mm/s per PWM unit for this model.
unsigned long clockMs = 0;
std::array<bool, SENSOR_COUNT> sensorInputs{};
std::array<int, 48> pinLevels{};

struct Point { double x, y; };
Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point p, double scale) { return {p.x * scale, p.y * scale}; }
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
Point forward(double angle) { return {std::cos(angle), std::sin(angle)}; }

struct Pose { Point center; double angle = 0; };
struct Rect { double x, y, width, height; };
struct Box {
    double x, y, width, height;
    double angle = 0;
    std::string label = "START / FINISH";
};
struct InvertedZone {
    double cx, cy, length, width, angle, lineWidth;
};
struct Checkpoint { Point center; double angle; };
using Path = std::vector<Point>;
struct Track {
    double width = 1320;
    double height = 620;
    Pose start;
    std::vector<Path> paths;
    std::vector<Rect> darkZones;
    std::vector<Box> boxes;
    std::vector<Checkpoint> checkpoints;
    std::vector<InvertedZone> invertedZones;
    std::vector<Point> stopMarkers;
};

void appendArc(Path& path, Point center, double radius, double startAngle, double endAngle, int steps) {
    for (int i = 1; i <= steps; ++i) {
        const double angle = startAngle + (endAngle - startAngle) * i / steps;
        path.push_back(center + forward(angle) * radius);
    }
}

void appendDashedArc(std::vector<Path>& paths, Point center, double radius, double startAngle,
                     double endAngle, double dashMm, double gapMm) {
    const double sweep = endAngle - startAngle;
    const double dir = sweep >= 0 ? 1.0 : -1.0;
    const double totalLen = std::abs(sweep) * radius;
    const double pitch = dashMm + gapMm;
    for (double s = 0.0; s < totalLen; s += pitch) {
        const double sEnd = std::min(totalLen, s + dashMm);
        if (sEnd - s < 2.0) break;
        const double a0 = startAngle + dir * (s / radius);
        const double a1 = startAngle + dir * (sEnd / radius);
        Path dash{center + forward(a0) * radius};
        const int steps = std::max(4, static_cast<int>(std::ceil((sEnd - s) / 8.0)));
        appendArc(dash, center, radius, a0, a1, steps);
        paths.push_back(std::move(dash));
    }
}

void appendGearArc(Path& path, Point center, double baseRadius, double toothAmp, int teeth,
                   double startAngle, double endAngle, int steps) {
    for (int i = 1; i <= steps; ++i) {
        const double theta = startAngle + (endAngle - startAngle) * i / steps;
        const double phase = 2.0 * teeth * (theta - startAngle);
        const double radius = baseRadius + 0.5 * toothAmp * (1.0 - std::cos(phase));
        path.push_back(center + forward(theta) * radius);
    }
}

void addHexagons(std::vector<Path>& paths, Point hexEntry) {
    const double hexY = hexEntry.y;
    const double hexW = hrc::hexagonPitchMm;
    const double hexSide = hexW / std::sqrt(3.0);
    const double hexHalfWall = hexSide * 0.5;
    for (int h = 0; h < 3; ++h) {
        const double xL = hexEntry.x + h * hexW;
        const double xM = xL + hexW * 0.5;
        const double xR = xL + hexW;
        paths.push_back({{xL, hexY - hexHalfWall}, {xL, hexY + hexHalfWall}});
        paths.push_back({{xL, hexY - hexHalfWall}, {xM, hexY - hexSide}, {xR, hexY - hexHalfWall}});
        paths.push_back({{xL, hexY + hexHalfWall}, {xM, hexY + hexSide}, {xR, hexY + hexHalfWall}});
        if (h == 2) {
            paths.push_back({{xR, hexY - hexHalfWall}, {xR, hexY + hexHalfWall}});
        }
    }
}

Track makeTrack(const std::string& id) {
    const double apex = (LINE_HEX_PREFER_RIGHT ? 1 : -1) * hrc::hexagonPitchMm / std::sqrt(3.0);
    if (id == "hrc2026") {
        // 4000 x 3000 mm official HRC 2026 competition track matching reference CAD.
        std::vector<Path> paths;
        std::vector<Box> boxes;
        std::vector<InvertedZone> invertedZones;
        std::vector<Point> stopMarkers;

        // 1. Start Box (300 x 300 mm, lower-center-left) exiting down-left (120 deg).
        const double startAngle = 2.0 * pi / 3.0;
        const Point startCenter{1480.0, 2150.0};
        boxes.push_back({startCenter.x - 150.0, startCenter.y - 150.0, 300.0, 300.0, startAngle, "START"});
        const Point startEdge = startCenter + forward(startAngle) * 150.0;
        const Point botCurveEntry = startEdge + forward(startAngle) * 180.0;

        // 2. Bottom R175 clockwise hairpin -> Dao mau (350 mm) -> CCW curve -> Middle-left R175.
        const double r175 = hrc::hairpinRadiusMm;
        const Point botCurveCenter = botCurveEntry + forward(startAngle + pi / 2.0) * r175;
        Path lowerLoop{startEdge, botCurveEntry};
        appendArc(lowerLoop, botCurveCenter, r175, startAngle - pi / 2.0, startAngle + pi / 2.0, 36);
        const Point botCurveExit = lowerLoop.back();
        const double daoAngle = -pi / 3.0;
        const Point daoStart = botCurveExit + forward(daoAngle) * 100.0;
        const Point daoEnd = daoStart + forward(daoAngle) * hrc::invertedZoneLengthMm;
        const Point daoMid = (daoStart + daoEnd) * 0.5;
        invertedZones.push_back({daoMid.x, daoMid.y, hrc::invertedZoneLengthMm, 200.0, daoAngle, lineWidth});
        const Point ccwEntry = daoEnd + forward(daoAngle) * 30.0;
        const double ccwRadius = 110.0;
        const Point ccwCenter = ccwEntry + forward(daoAngle - pi / 2.0) * ccwRadius;
        lowerLoop.push_back(ccwEntry);
        appendArc(lowerLoop, ccwCenter, ccwRadius, daoAngle + pi / 2.0, -pi / 2.0, 24);
        // Middle-left R175 clockwise hairpin entering bottom at y = 1680.1, exiting top at y = 1330.1.
        const double hexY = lowerLoop.back().y - 2.0 * r175;
        const double midLeftX = 680.0;
        const Point midCurveEntry{midLeftX, lowerLoop.back().y};
        const Point midCurveCenter{midLeftX, hexY + r175};
        lowerLoop.push_back(midCurveEntry);
        appendArc(lowerLoop, midCurveCenter, r175, pi / 2.0, 3.0 * pi / 2.0, 36);
        const Point hexEntry{920.0, hexY};
        lowerLoop.push_back(hexEntry);
        paths.push_back(std::move(lowerLoop));

        // 3. 3 Hexagons (400 mm each, x = 920 .. 2120) traversed left-to-right.
        addHexagons(paths, hexEntry);
        const double hexW = hrc::hexagonPitchMm;
        const Point hexExit{hexEntry.x + 3.0 * hexW, hexY};

        // 4. Straight through X-crossing -> Gear (12 o'clock -> 6 o'clock) + "Mat line" dashed arc + R231.
        const double rGearOuter = 2.0 * hrc::gearInnerRadiusMm; // 462 mm concentric with R231.
        const Point gearCenter{3250.0, hexY + rGearOuter};
        const Point gearTop{gearCenter.x, hexY};
        paths.push_back({hexExit, gearTop});

        Path gearRight{gearTop};
        appendGearArc(gearRight, gearCenter, rGearOuter, 36.0, 6, -pi / 2.0, pi / 2.0, 144);
        paths.push_back(std::move(gearRight));

        // Inner R231 circle.
        Path innerCircle{gearCenter + forward(0.0) * hrc::gearInnerRadiusMm};
        appendArc(innerCircle, gearCenter, hrc::gearInnerRadiusMm, 0.0, 2.0 * pi, 72);
        paths.push_back(std::move(innerCircle));

        // "Mat line" dashed arc from 6 o'clock (pi/2) clockwise to ~10:15 o'clock (14 dashes, 13 gaps).
        const double matDash = 45.0;
        const double matGap = 30.0;
        const double matSweepRad = (13.0 * (matDash + matGap) + matDash) / rGearOuter;
        const double matEndAngle = pi / 2.0 + matSweepRad;
        appendDashedArc(paths, gearCenter, rGearOuter, pi / 2.0, matEndAngle, matDash, matGap);

        // STOP #4 (~7:40 o'clock, dash #6) & STOP #3 (~9:50 o'clock, dash #13): radial inward spokes to R231.
        for (int dashIdx : {5, 12}) {
            const double spokeTheta = pi / 2.0 + (dashIdx * (matDash + matGap) + 0.5 * matDash) / rGearOuter;
            const Point outerPt = gearCenter + forward(spokeTheta) * rGearOuter;
            const Point innerPt = gearCenter + forward(spokeTheta) * hrc::gearInnerRadiusMm;
            paths.push_back({outerPt, innerPt});
            stopMarkers.push_back((outerPt + innerPt) * 0.5);
        }

        // 5. Tangent diagonal from "Mat line" exit through X-crossing -> V0 -> V2 -> R218 (CCW) -> top straight.
        const Point matExit = gearCenter + forward(matEndAngle) * rGearOuter;
        const double diagHeading = matEndAngle + pi / 2.0 - 2.0 * pi; // ~ -53.5 deg (up-right).
        const double r218 = hrc::upperLoopRadiusMm;
        const double topY = 200.0;
        const double r218ThetaEntry = diagHeading + pi / 2.0;
        const Point r218EntryFromOrigin = forward(r218ThetaEntry) * r218;
        const double diagLenTo218 = (topY + r218 + r218EntryFromOrigin.y - matExit.y) / std::sin(diagHeading);
        const Point r218Entry = matExit + forward(diagHeading) * diagLenTo218;
        const Point c218{r218Entry.x - r218EntryFromOrigin.x, topY + r218};

        Path upperLoop{matExit, r218Entry};
        appendArc(upperLoop, c218, r218, r218ThetaEntry, -pi / 2.0, 48);

        // STOP #2 (at V0) and STOP #1 (chord V1-V2) on upper-right triangle.
        const double tCross = (hexY - matExit.y) / std::sin(diagHeading);
        const Point v0 = matExit + forward(diagHeading) * (tCross + 260.0);
        const Point v2 = matExit + forward(diagHeading) * (tCross + 650.0);
        const Point v1{2580.0, topY};
        paths.push_back({v1, v2});
        stopMarkers.push_back(v1 * 0.55 + v2 * 0.45);
        const Point stop2End = v1 * 0.48 + v2 * 0.52;
        paths.push_back({v0, stop2End});
        stopMarkers.push_back((v0 + stop2End) * 0.5);

        // 6. Top straight (<-) -> HUST corridor (720 mm tall, 288 mm H) -> Go giam toc -> Finish Box (300 x 300).
        const double hustTop = topY;
        const double hustBot = topY + 720.0;
        const double hustMid = topY + 360.0;
        const double finishCx = 330.0;
        const double hRightX = finishCx + 288.0; // 618.0 -> H width = 288 mm.

        // Continue top straight across T -> S -> U -> H -> down through Go giam toc -> Finish Box.
        upperLoop.push_back({1780.0, hustTop});
        upperLoop.push_back({1320.0, hustTop});
        upperLoop.push_back({1320.0, hustMid});
        upperLoop.push_back({1608.0, hustMid});
        upperLoop.push_back({1608.0, hustBot});
        upperLoop.push_back({840.0, hustBot});
        upperLoop.push_back({840.0, hustTop});
        upperLoop.push_back({hRightX, hustTop});
        upperLoop.push_back({hRightX, hustMid});
        upperLoop.push_back({finishCx, hustMid});
        const double finishBoxTop = 2480.0;
        upperLoop.push_back({finishCx, finishBoxTop});
        paths.push_back(std::move(upperLoop));

        // Decorative T stem & U right leg (non-conflicting T-branches skipped by Temporal Filtering).
        paths.push_back({{1924.0, hustTop}, {1924.0, hustBot}});
        paths.push_back({{1128.0, hustBot}, {1128.0, hustTop}});

        // 3 Go giam toc bars (300 x 18 mm, 100 mm pitch) across the H exit straight.
        for (unsigned i = 0; i < hrc::speedBumpCount; ++i) {
            const double barY = 1980.0 + i * hrc::speedBumpPitchMm;
            paths.push_back({{finishCx - hrc::speedBumpWidthMm / 2.0, barY},
                             {finishCx + hrc::speedBumpWidthMm / 2.0, barY}});
        }

        // Separate 300 x 300 mm Finish Box at bottom-left aligned with H exit straight.
        boxes.push_back({finishCx - 150.0, finishBoxTop, 300.0, 300.0, 0.0, "FINISH"});

        // Order stopMarkers as STOP #1, #2, #3, #4.
        std::vector<Point> orderedStops{stopMarkers[2], stopMarkers[3], stopMarkers[1], stopMarkers[0]};

        return {hrc::competitionWidthMm, hrc::competitionHeightMm, {startCenter, startAngle},
                std::move(paths), {}, std::move(boxes),
                {{daoMid, daoAngle}, {{hexEntry.x - 80, hexY}, 0},
                 {{hexEntry.x + 0.5 * hexW, hexY + apex}, 0},
                 {{hexEntry.x + 1.5 * hexW, hexY + apex}, 0},
                 {{hexEntry.x + 2.5 * hexW, hexY + apex}, 0},
                 {gearTop, 0}, {{gearCenter.x, gearCenter.y + rGearOuter}, pi},
                 {matExit, diagHeading}, {{1780, hustTop}, pi},
                 {{1320, hustMid - 100}, pi / 2}, {{1608, hustMid + 100}, pi / 2},
                 {{840, hustMid}, -pi / 2}, {{hRightX, hustMid - 100}, pi / 2},
                 {{finishCx, 2250}, pi / 2}, {{finishCx, finishBoxTop - 20.0}, pi / 2}},
                std::move(invertedZones), std::move(orderedStops)};
    }
    if (id == "hexagon") {
        std::vector<Path> paths{{{95, 310}, {500, 310}}, {{1700, 310}, {2150, 310}}};
        addHexagons(paths, {500, 310});
        return {2200, 620, {{155, 310}}, std::move(paths), {}, {}, {{{700, 310 + apex}, 0}, {{1100, 310 + apex}, 0}, {{1500, 310 + apex}, 0}, {{2050, 310}, 0}}, {}, {}};
    }
    if (id == "right90" || id == "left90") {
        const double side = id == "right90" ? 1 : -1;
        const Point vertex{1200, 310};
        return {1600, 1000, {{155, 310}}, {{{95, 310}, vertex, {1200, 310 + side * 300}}},
                {}, {}, {{{1200, 310 + side * 240}, side * pi / 2}}, {}, {}};
    }
    if (id == "curve") {
        Path path{{95, 230}, {540, 230}};
        for (int i = 1; i <= 30; ++i) {
            const double angle = -pi / 2 + i * pi / 60;
            path.push_back(Point{540, 330} + forward(angle) * 100);
        }
        path.push_back({640, 557});
        return {1320, 620, {{155, 230}}, {path}, {}, {}, {{{640, 510}, pi / 2}}, {}, {}};
    }
    if (id == "corner") {
        const Point vertex{790, 205};
        const double exitAngle = 2 * pi / 3;
        return {1320, 620, {{155, 205}}, {{{95, 205}, vertex, vertex + forward(exitAngle) * 370}},
                {}, {}, {{vertex + forward(exitAngle) * 305, exitAngle}}, {}, {}};
    }
    if (id == "cross") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {1220, 310}}, {{715, 100}, {715, 510}}}, {}, {}, {{{1155, 310}, 0}}, {}, {}};
    }
    if (id == "gap") {
        // The distance test and canvas both use round caps. Leave 100 mm
        // of white between their edges, not between the segment endpoints.
        return {1320, 620, {{155, 310}}, {{{95, 310}, {655 - lineWidth / 2, 310}},
                                         {{755 + lineWidth / 2, 310}, {1220, 310}}},
                {}, {}, {{{1155, 310}, 0}}, {}, {}};
    }
    if (id == "finish") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {820, 310}}}, {{820, 160, 400, 300}}, {}, {{{820, 310}, 0}}, {}, {}};
    }
    return {1320, 620, {{155, 310}}, {{{95, 310}, {1230, 310}}}, {}, {}, {{{1155, 310}, 0}}, {}, {}};
}

double distanceSquared(Point point, Point start, Point end) {
    const Point segment = end - start;
    const double fraction = std::clamp(dot(point - start, segment) / dot(segment, segment), 0.0, 1.0);
    const Point offset = point - (start + segment * fraction);
    return dot(offset, offset);
}

// Cache nearby segments for many full laps. Each process runs one fixed track.
struct SegmentGrid {
    static constexpr int cell = 80, cols = 52, rows = 40;
    using Segment = std::pair<Point, Point>;
    std::vector<Segment> cells[rows][cols];
    explicit SegmentGrid(const Track& track) {
        for (const auto& path : track.paths) for (std::size_t i = 1; i < path.size(); ++i) {
            const Point a = path[i-1], b = path[i];
            const double r = lineWidth / 2;
            for (int y = std::max(0, int((std::min(a.y,b.y)-r)/cell));
                 y < rows && y*cell <= std::max(a.y,b.y)+r; ++y)
                for (int x = std::max(0, int((std::min(a.x,b.x)-r)/cell));
                     x < cols && x*cell <= std::max(a.x,b.x)+r; ++x)
                    cells[y][x].emplace_back(a,b);
        }
    }
    bool dark(Point p) const {
        if (p.x < 0 || p.y < 0 || p.x >= cols*cell || p.y >= rows*cell) return false;
        for (const auto& seg : cells[int(p.y/cell)][int(p.x/cell)])
            if (distanceSquared(p, seg.first, seg.second) <= lineWidth*lineWidth/4) return true;
        return false;
    }
};

bool isDark(Point point, const Track& track) {
    for (const auto& inv : track.invertedZones) {
        const Point d = point - Point{inv.cx, inv.cy};
        const double along = dot(d, forward(inv.angle));
        const double across = dot(d, forward(inv.angle + pi / 2.0));
        if (std::abs(along) <= inv.length / 2.0 && std::abs(across) <= inv.width / 2.0) {
            return std::abs(across) > inv.lineWidth / 2.0;
        }
    }
    for (const auto& zone : track.darkZones) {
        if (point.x >= zone.x && point.x <= zone.x + zone.width &&
            point.y >= zone.y && point.y <= zone.y + zone.height) return true;
    }
    const double borderRadiusSq = (boxBorderWidth * boxBorderWidth) / 4.0;
    for (const auto& box : track.boxes) {
        const Point boxCenter{box.x + box.width / 2.0, box.y + box.height / 2.0};
        const Point d = point - boxCenter;
        const Point local{dot(d, forward(box.angle)), dot(d, forward(box.angle + pi / 2.0))};
        const double hw = box.width / 2.0;
        const double hh = box.height / 2.0;
        const Point tl{-hw, -hh};
        const Point tr{hw, -hh};
        const Point bl{-hw, hh};
        const Point br{hw, hh};
        if (distanceSquared(local, tl, tr) <= borderRadiusSq ||
            distanceSquared(local, bl, br) <= borderRadiusSq ||
            distanceSquared(local, tl, bl) <= borderRadiusSq ||
            distanceSquared(local, tr, br) <= borderRadiusSq) {
            return true;
        }
        if (local.x > -hw && local.x < hw && local.y > -hh && local.y < hh) {
            return false;
        }
    }
    static const SegmentGrid grid(track);
    return grid.dark(point);
}

void sampleSensors(const Pose& pose, const Track& track) {
    const Point center = pose.center + forward(pose.angle) * sensorAhead;
    const Point right = forward(pose.angle + pi / 2);
    for (std::size_t i = 0; i < sensorInputs.size(); ++i) {
        sensorInputs[i] = isDark(center + right * (static_cast<int>(i) - 2) * sensorSpacing, track);
        if (flipRate && uniform(0, 1) < flipRate) sensorInputs[i] = !sensorInputs[i];
    }
}

void sendCommand(const std::string& command) {
    for (const char c : command + '\n') Serial.input.push_back(c);
    loop();
}

void advancePoseWheels(Pose& pose, double leftMmS, double rightMmS) {
    const double dt = (LINE_PERIOD_US / 1000) / 1000.0;
    const double turn = (leftMmS - rightMmS) * dt / wheelTrack;
    pose.center = pose.center + forward(pose.angle + turn / 2) * ((leftMmS + rightMmS) * dt / 2);
    pose.angle += turn;
}

double moveTowardZero(double value, double maxDelta) {
    if (std::abs(value) <= maxDelta) return 0.0;
    return value > 0 ? value - maxDelta : value + maxDelta;
}

bool crossedCheckpoint(Point previous, Point current, const Checkpoint& checkpoint) {
    const Point direction = forward(checkpoint.angle);
    const double before = dot(previous - checkpoint.center, direction);
    const double after = dot(current - checkpoint.center, direction);
    if (before >= 0 || after < 0) return false;
    const Point crossing = previous + (current - previous) * (-before / (after - before));
    return std::abs(dot(crossing - checkpoint.center, forward(checkpoint.angle + pi / 2))) <= 35;
}

void writePoint(Point point) { std::cout << '[' << point.x << ',' << point.y << ']'; }

void writeTrack(const Track& track) {
    std::cout << "{\"width\":" << track.width << ",\"height\":" << track.height
              << ",\"lineWidth\":" << lineWidth
              << ",\"sensorAhead\":" << sensorAhead << ",\"sensorSpacing\":" << sensorSpacing
              << ",\"wheelTrack\":" << wheelTrack << ",\"start\":";
    writePoint(track.start.center);
    std::cout << ",\"startAngle\":" << track.start.angle << ",\"paths\":[";
    for (std::size_t i = 0; i < track.paths.size(); ++i) {
        if (i) std::cout << ',';
        std::cout << '[';
        for (std::size_t j = 0; j < track.paths[i].size(); ++j) {
            if (j) std::cout << ',';
            writePoint(track.paths[i][j]);
        }
        std::cout << ']';
    }
    std::cout << "],\"zones\":[";
    for (std::size_t i = 0; i < track.darkZones.size(); ++i) {
        if (i) std::cout << ',';
        const auto& zone = track.darkZones[i];
        std::cout << '[' << zone.x << ',' << zone.y << ',' << zone.width << ',' << zone.height << ']';
    }
    std::cout << "],\"invertedZones\":[";
    for (std::size_t i = 0; i < track.invertedZones.size(); ++i) {
        if (i) std::cout << ',';
        const auto& inv = track.invertedZones[i];
        std::cout << '[' << inv.cx << ',' << inv.cy << ',' << inv.length << ','
                  << inv.width << ',' << inv.angle << ',' << inv.lineWidth << ']';
    }
    std::cout << "],\"boxes\":[";
    for (std::size_t i = 0; i < track.boxes.size(); ++i) {
        if (i) std::cout << ',';
        const auto& box = track.boxes[i];
        std::cout << '[' << box.x << ',' << box.y << ',' << box.width << ',' << box.height
                  << ',' << box.angle << ",\"" << box.label << "\"]";
    }
    std::cout << "],\"checkpoints\":[";
    for (std::size_t i = 0; i < track.checkpoints.size(); ++i) {
        if (i) std::cout << ',';
        const auto& checkpoint = track.checkpoints[i];
        std::cout << '[' << checkpoint.center.x << ',' << checkpoint.center.y << ',' << checkpoint.angle << ']';
    }
    std::cout << "],\"stopMarkers\":[";
    for (std::size_t i = 0; i < track.stopMarkers.size(); ++i) {
        if (i) std::cout << ',';
        writePoint(track.stopMarkers[i]);
    }
    std::cout << "]}";
}

void writeFrame(const Pose& pose, unsigned long ms, double distance,
                double velLeftMmS = 0.0, double velRightMmS = 0.0) {
    const auto& status = modesStatus();
    const int stby = pinLevels[MOTOR_STBY_PIN] == HIGH ? 1 : 0;
    const int ain1 = pinLevels[MOTOR_AIN1_PIN] == HIGH ? 1 : 0;
    const int ain2 = pinLevels[MOTOR_AIN2_PIN] == HIGH ? 1 : 0;
    const int bin1 = pinLevels[MOTOR_BIN1_PIN] == HIGH ? 1 : 0;
    const int bin2 = pinLevels[MOTOR_BIN2_PIN] == HIGH ? 1 : 0;
    std::cout << "{\"t\":" << ms << ",\"x\":" << pose.center.x << ",\"y\":" << pose.center.y
              << ",\"angle\":" << pose.angle << ",\"distance\":" << distance << ",\"bits\":\"";
    for (bool active : status.sensors.active) std::cout << active;
    std::cout << "\",\"mode\":\"" << modeName(status.mode)
              << "\",\"line\":\"" << lineStateName(status.sensors.state) << "\",\"armed\":" << status.armed
              << ",\"running\":" << status.running << ",\"error\":" << status.error
              << ",\"left\":" << status.leftCommand << ",\"right\":" << status.rightCommand
              << ",\"vl\":" << (velLeftMmS / 1000.0) << ",\"vr\":" << (velRightMmS / 1000.0)
              << ",\"bump\":" << (status.bumpActive ? 1 : 0)
              << ",\"gear\":" << (status.gearActive ? 1 : 0)
              << ",\"braking\":" << (motorIsBraking() ? 1 : 0)
              << ",\"stby\":" << stby << ",\"ain1\":" << ain1 << ",\"ain2\":" << ain2
              << ",\"bin1\":" << bin1 << ",\"bin2\":" << bin2
              << ",\"stop\":\"" << (status.running ? "" : status.stopReason) << "\"}";
}
}

FakeSerial Serial;
unsigned long micros() { return clockMs * 1000; }
unsigned long millis() { return clockMs; }
void pinMode(int, int) {}
void digitalWrite(int pin, int value) {
    if (pin >= 0 && static_cast<std::size_t>(pin) < pinLevels.size()) pinLevels[pin] = value;
}
int digitalRead(int pin) {
    const auto sensor = std::find(SENSOR_PINS.begin(), SENSOR_PINS.end(), pin);
    if (sensor == SENSOR_PINS.end()) return HIGH;
    return sensorInputs[sensor - SENSOR_PINS.begin()] != INVERT_LINE_SENSOR ? HIGH : LOW;
}
int analogRead(int) { return -1; }
void analogReadResolution(uint8_t) {}
void analogSetPinAttenuation(int, int) {}
bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
bool ledcWrite(uint8_t, uint32_t) { return true; }
int gpio_set_level(gpio_num_t pin, unsigned int level) {
    digitalWrite(static_cast<int>(pin), level ? HIGH : LOW);
    return 0;
}

int main(int argc, char** argv) {
    const bool trial = argc == 3 && std::string(argv[1]) == "--trial";
    if (!trial && argc != 1 && argc != 5 && argc != 8 && argc != 9) return 2;
    std::cout << std::fixed;
    std::cout.precision(6);
    if (argc == 1) {
        std::cout << "{\"kp\":" << PID_KP << ",\"ki\":" << PID_KI << ",\"kd\":" << PID_KD
                  << ",\"speed\":" << BASE_SPEED << ",\"pivot\":" << LINE_PIVOT_PWM
                  << ",\"bump\":" << LINE_BUMP_PWM << ",\"maxSpeed\":" << MAX_SPEED
                  << ",\"stepMs\":" << (LINE_PERIOD_US / 1000)
                  << ",\"runMs\":" << LINE_FOLLOW_MAX_RUN_MS << "}\n";
        return 0;
    }

    const unsigned seed = trial ? std::stoul(argv[2]) : 0;
    randomBits.seed(seed);
    const double mismatch = trial ? uniform(-0.15, 0.15) : 0;
    const double lagMs = trial ? uniform(10, 80) : (argc == 9 ? std::atoi(argv[8]) : 0);
    const double loss = trial ? uniform(0, 0.30) : 0;
    const double offset = trial ? uniform(-15, 15) : 0;
    const double heading = trial ? uniform(-10, 10) : 0;
    if (trial) {
        flipRate = uniform(0, 0.05);
        lineWidth = uniform(16, 22);
    }
    const Track track = makeTrack(trial ? "hrc2026" : argv[1]);
    Pose pose = track.start;
    pose.center = pose.center + forward(pose.angle + pi/2) * offset;
    pose.angle += heading * pi / 180;
    setup();
    sendCommand("MODE LINE_FOLLOW");
    if (argc >= 8) {
        sendCommand(std::string("KP=") + argv[2]);
        sendCommand(std::string("KI=") + argv[3]);
        sendCommand(std::string("KD=") + argv[4]);
        sendCommand(std::string("SPD=") + argv[5]);
        sendCommand(std::string("PIVOT=") + argv[6]);
        sendCommand(std::string("BUMP=") + argv[7]);
    } else if (!trial) {
        sendCommand(std::string("KP=") + argv[2]);
        sendCommand(std::string("KD=") + argv[3]);
        sendCommand(std::string("SPD=") + argv[4]);
    }
    sendCommand("ARM");
    for (unsigned int i = 0; i < LINE_START_VALID_SAMPLES; ++i) {
        sampleSensors(pose, track);
        clockMs += (LINE_PERIOD_US / 1000);
        loop();
    }
    sendCommand("GO");
    const unsigned long startedAt = clockMs;

    if (!trial) { std::cout << "{\"track\":"; writeTrack(track); }
    double distance = 0;
    std::size_t nextCheckpoint = 0;
    bool reached = false;
    // Optional first-order wheel response for sensitivity tests, not measured RPM.

    const double response = lagMs > 0 ? 1.0 - std::exp(-0.001 * LINE_PERIOD_US / lagMs) : 1.0;
    double velLeftMmS = 0.0;
    double velRightMmS = 0.0;
    if (!trial) { std::cout << ",\"frames\":["; writeFrame(pose, 0, distance); }
    while (modesStatus().running) {
        const Point previous = pose.center;
        velLeftMmS += response * (modesStatus().leftCommand * speedPerPwm * (1-loss) * (1+mismatch/2) - velLeftMmS);
        velRightMmS += response * (modesStatus().rightCommand * speedPerPwm * (1-loss) * (1-mismatch/2) - velRightMmS);
        advancePoseWheels(pose, velLeftMmS, velRightMmS);
        const Point movement = pose.center - previous;
        distance += std::hypot(movement.x, movement.y);
        sampleSensors(pose, track);
        clockMs += (LINE_PERIOD_US / 1000);
        loop();
        if (modesStatus().running && nextCheckpoint < track.checkpoints.size() &&
            crossedCheckpoint(previous, pose.center, track.checkpoints[nextCheckpoint])) {
            reached = ++nextCheckpoint == track.checkpoints.size();
            if (reached && track.boxes.empty() && track.darkZones.empty()) sendCommand("STOP");
        }
        if (!trial) { std::cout << ','; writeFrame(pose, clockMs - startedAt, distance, velLeftMmS, velRightMmS); }
    }
    const auto stopMs = clockMs - startedAt;
    // Step through TB6612FNG Short Brake window (~250 ms) with rapid dynamic braking deceleration.
    const double brakeDecelMmS2 = 8000.0;
    const double dt = (LINE_PERIOD_US / 1000) / 1000.0;
    unsigned long brakeElapsedMs = 0;
    while (motorIsBraking() && brakeElapsedMs < 500) {
        const Point previous = pose.center;
        velLeftMmS = moveTowardZero(velLeftMmS, brakeDecelMmS2 * dt);
        velRightMmS = moveTowardZero(velRightMmS, brakeDecelMmS2 * dt);
        advancePoseWheels(pose, velLeftMmS, velRightMmS);
        const Point movement = pose.center - previous;
        distance += std::hypot(movement.x, movement.y);
        sampleSensors(pose, track);
        clockMs += (LINE_PERIOD_US / 1000);
        brakeElapsedMs += (LINE_PERIOD_US / 1000);
        loop();
        if (!trial) { std::cout << ','; writeFrame(pose, clockMs - startedAt, distance, velLeftMmS, velRightMmS); }
    }
    // Crossing the entrance alone cannot pass a parking test.
    const auto parked = [&](const auto& zone, const char* reason) {
        return std::string(modesStatus().stopReason) == reason &&
               pose.center.x >= zone.x && pose.center.x <= zone.x + zone.width &&
               pose.center.y >= zone.y && pose.center.y <= zone.y + zone.height;
    };
    if (!track.darkZones.empty()) reached = reached && parked(track.darkZones.back(), "FINISH_MARKER");
    if (!track.boxes.empty()) reached = reached && parked(track.boxes.back(), "FINISH_BOX");
    if (trial) {
        std::cout << seed << ',' << mismatch << ',' << lagMs << ',' << loss << ',' << offset << ','
                  << heading << ',' << flipRate << ',' << lineWidth << ',' << nextCheckpoint << ','
                  << reached << ',' << stopMs << ',' << (stopMs ? modesStatus().stopReason : "NO_START")
                  << ',' << pose.center.x << ',' << pose.center.y << '\n';
        return 0;
    }
    std::cout << "],\"checkpointsPassed\":" << nextCheckpoint << ",\"checkpointReached\":" << reached << "}\n";
}
