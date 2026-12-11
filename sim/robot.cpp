#include <Arduino.h>
#include <driver/gpio.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "config.h"
#include "hrc_course.h"
#include "modes.h"
#include "tuning.h"
#include "line_follow.h"

void setup();
void loop();

namespace {
constexpr double pi = 3.141592653589793;
constexpr double lineWidth = 18;
constexpr double boxBorderWidth = 3.5; // 0.35 cm START/FINISH box border on HRC2026 CAD.
constexpr double wheelTrack = hrc::wheelTrackMm;
constexpr double sensorAhead = hrc::sensorAheadMm;
constexpr double sensorSpacing = 12;
constexpr double speedPerPwm = hrc::mmPerSecondPerPwm; // mm/s per PWM unit for this model.
unsigned long clockMs = 0;
std::array<bool, SENSOR_COUNT> sensorInputs{};

struct Point { double x, y; };
Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point p, double scale) { return {p.x * scale, p.y * scale}; }
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
Point forward(double angle) { return {std::cos(angle), std::sin(angle)}; }

struct Pose { Point center; double angle = 0; };
struct Rect { double x, y, width, height; };
struct OrientedRect { double cx, cy, angle, length, width; };
struct Checkpoint { Point center; double angle; };
using Path = std::vector<Point>;
struct Track {
    double width = 1320;
    double height = 620;
    Pose start;
    std::vector<Path> paths;
    std::vector<Path> thinPaths;
    std::vector<Path> lightPaths;
    std::vector<Rect> darkZones;
    std::vector<OrientedRect> orientedZones;
    std::vector<Rect> speedBumps;
    std::vector<Rect> boxes;
    std::vector<Checkpoint> checkpoints;
};

void addHustLetters(std::vector<Path>& paths, double xLeft, double yTop) {
    constexpr double S = 144.0;
    constexpr double H = 720.0;
    const double xU = xLeft + 4.0 * S;
    const double xS = xU + 4.0 * S;
    const double xT = xS + 4.0 * S;

    // Continuous top spine from T -> S -> U -> H (T-junctions default straight through)
    paths.push_back({{xT + 3.0 * S, yTop}, {xU + 2.0 * S, yTop}});
    paths.push_back({{xU + 1.0 * S, yTop}, {xLeft + 2.0 * S, yTop}});
    paths.push_back({{xLeft + 1.0 * S, yTop}, {xLeft, yTop}});

    // H body + outer left vertical leg (extends down past bottom-left T-junction)
    paths.push_back({
        {xLeft, yTop}, {xLeft + S, yTop}, {xLeft + S, yTop + 2.0 * S},
        {xLeft + 2.0 * S, yTop + 2.0 * S}, {xLeft + 2.0 * S, yTop}, {xLeft + 3.0 * S, yTop},
        {xLeft + 3.0 * S, yTop + H}, {xLeft + 2.0 * S, yTop + H},
        {xLeft + 2.0 * S, yTop + 3.0 * S}, {xLeft + S, yTop + 3.0 * S},
        {xLeft + S, yTop + H}, {xLeft, yTop + H}
    });

    // U body (with 90-deg open U-notch)
    paths.push_back({
        {xU, yTop}, {xU + S, yTop}, {xU + S, yTop + 4.0 * S},
        {xU + 2.0 * S, yTop + 4.0 * S}, {xU + 2.0 * S, yTop}, {xU + 3.0 * S, yTop},
        {xU + 3.0 * S, yTop + H}, {xU, yTop + H}, {xU, yTop}
    });

    // S body (T-junctions at top bar)
    paths.push_back({
        {xS + 3.0 * S, yTop}, {xS + 3.0 * S, yTop + S}, {xS + S, yTop + S},
        {xS + S, yTop + 2.0 * S}, {xS + 3.0 * S, yTop + 2.0 * S}, {xS + 3.0 * S, yTop + H},
        {xS, yTop + H}, {xS, yTop + 4.0 * S}, {xS + 2.0 * S, yTop + 4.0 * S},
        {xS + 2.0 * S, yTop + 3.0 * S}, {xS, yTop + 3.0 * S}, {xS, yTop}
    });

    // T body (T-junctions at top bar)
    paths.push_back({
        {xT + 3.0 * S, yTop}, {xT + 3.0 * S, yTop + S}, {xT + 2.0 * S, yTop + S},
        {xT + 2.0 * S, yTop + H}, {xT + S, yTop + H}, {xT + S, yTop + S},
        {xT, yTop + S}, {xT, yTop}
    });
}

void addArc(Path& path, Point& pos, double& heading, double radius, double turnRad, int steps) {
    const double signedRadius = turnRad >= 0 ? radius : -radius;
    const Point center = pos + forward(heading + pi / 2) * signedRadius;
    for (int i = 1; i <= steps; ++i) {
        const double angle = heading + turnRad * i / steps;
        path.push_back(center - forward(angle + pi / 2) * signedRadius);
    }
    pos = path.back();
    heading += turnRad;
}

Track makeTrack(const std::string& id) {
    if (id == "hrc2026") {
        constexpr double ox = 180.0;
        constexpr double oy = 180.0;
        Path outer{{ox + 2000, oy + 1400}};
        double heading = pi / 2;
        for (const auto& segment : hrc::route) {
            const Point start = outer.back();
            if (segment.turnRad == 0) {
                outer.push_back(start + forward(heading) * segment.lengthMm);
            } else if (segment.lengthMm > 0) {
                const double radius = segment.lengthMm / segment.turnRad;
                const Point center = start + forward(heading + pi / 2) * radius;
                for (int i = 1; i <= segment.subdivisions; ++i) {
                    const double angle = heading + segment.turnRad * i / segment.subdivisions;
                    outer.push_back(center - forward(angle + pi / 2) * radius);
                }
            }
            heading += segment.turnRad;
        }

        const Path branch{{ox + 1290.0, oy + 2000.0}, {ox + 1290.0, oy + 1000.0}, {ox + 500.0, oy + 500.0}};
        const Path tbar{{ox + 660.44, oy + 246.51}, {ox + 339.56, oy + 753.49}};
        return {2360.0, 2360.0, {{ox + 2000.0, oy + 1250.0}, pi / 2},
                {outer, branch, tbar}, {}, {}, {}, {}, {}, {{ox + 1850.0, oy + 1100.0, 300.0, 300.0}},
                {{{ox + 2000.0, oy + 1050.0}, pi / 2}}};
    }
    if (id == "hust_full") {
        constexpr double xLeft = 360.0;
        constexpr double yTop = 200.0;
        std::vector<Path> paths;
        addHustLetters(paths, xLeft, yTop);
        const double xEntry = xLeft + 15.0 * 144.0; // xT + 3*S
        paths.push_back({{xEntry + 340.0, yTop}, {xEntry, yTop}});
        paths.push_back({{xLeft, yTop}, {xLeft, 1620.0}});
        return {3000.0, 2000.0, {{xEntry + 240.0, yTop}, pi},
                paths, {}, {}, {}, {},
                {{xLeft - 150.0, 1220.0, 300.0, 18.0},
                 {xLeft - 150.0, 1338.0, 300.0, 18.0},
                 {xLeft - 150.0, 1456.0, 300.0, 18.0}},
                {{xLeft - 150.0, 1620.0, 300.0, 300.0}},
                {{{xLeft, 1770.0}, pi / 2}}};
    }
    if (id == "qual2026") {
        constexpr double deg = pi / 180.0;
        constexpr double xLeft = 560.0;
        constexpr double yTop = 260.0;
        std::vector<Path> paths;
        std::vector<Path> thinPaths;
        std::vector<Path> lightPaths;
        std::vector<OrientedRect> orientedZones;

        // 1. HUST letters + left straight down through 3 bumps into 300x300 Finish box
        addHustLetters(paths, xLeft, yTop);
        paths.push_back({{xLeft, yTop}, {xLeft, 2400.0}});

        // 2. R218 CCW loop & 2 STOP branches connecting into top-right of T
        const double xTTopRight = xLeft + 15.0 * 144.0; // 2720
        const Point r218Center{3520.0, 478.0};
        Path r218Loop{{xTTopRight, yTop}, {r218Center.x, yTop}};
        for (int i = 1; i <= 40; ++i) {
            const double ang = -pi / 2 + (225.0 * deg) * i / 40.0;
            r218Loop.push_back(r218Center + forward(ang) * 218.0);
        }
        const Point upperHub{2850.0, 1460.0};
        r218Loop.push_back(upperHub);
        paths.push_back(r218Loop);
        paths.push_back({{3220.0, 260.0}, {3380.0, 440.0}, {3100.0, 620.0}}); // STOP triangle branch

        // 3. Three 400 mm hexagons along y = 1460 -> gear wheel
        const double hexW = 400.0;
        const double hexSide = hexW / std::sqrt(3.0);
        const double hexHalf = hexSide * 0.5;
        const double hexY = 1460.0;
        for (int k = 0; k < 3; ++k) {
            const double x0 = 1080.0 + k * hexW;
            const double xm = x0 + hexW * 0.5;
            const double x1 = x0 + hexW;
            paths.push_back({
                {x0, hexY - hexHalf}, {xm, hexY - hexSide}, {x1, hexY - hexHalf},
                {x1, hexY + hexHalf}, {xm, hexY + hexSide}, {x0, hexY + hexHalf}, {x0, hexY - hexHalf}
            });
        }
        paths.push_back({{2280.0, hexY}, {2850.0, hexY}});

        // 4. Gear wheel teeth + dashed ArcGap + inner R231 circle
        Point gPos{2850.0, hexY};
        double gHead = 0.0;
        Path gearArc{gPos};
        addArc(gearArc, gPos, gHead, 450.0, 40.0 * deg, 16);
        addArc(gearArc, gPos, gHead, 24.1, -70.0 * deg, 18);
        addArc(gearArc, gPos, gHead, 82.1, 140.0 * deg, 28);
        addArc(gearArc, gPos, gHead, 18.2, -70.0 * deg, 18);
        addArc(gearArc, gPos, gHead, 77.4, 140.0 * deg, 28);
        addArc(gearArc, gPos, gHead, 19.8, -70.0 * deg, 18);
        addArc(gearArc, gPos, gHead, 83.7, 140.0 * deg, 28);
        addArc(gearArc, gPos, gHead, 22.9, -70.0 * deg, 18);
        addArc(gearArc, gPos, gHead, 74.4, 150.0 * deg, 28);
        addArc(gearArc, gPos, gHead, 28.6, -70.0 * deg, 18);
        paths.push_back(gearArc);
        Path innerCircle;
        for (int i = 0; i <= 48; ++i) {
            const double a = 2.0 * pi * i / 48.0;
            innerCircle.push_back(Point{2980.0, 1960.0} + forward(a) * 231.0);
        }
        paths.push_back(innerCircle);
        paths.push_back({{2980.0 - 231.0, 1960.0}, {2520.0, 1780.0}}); // STOP spoke

        // 5. Tilted 300x300 Start box -> R175 U-turn -> 350 mm Invert -> R175 S-curve -> Hexagon entry
        const Point startCenter{1760.0, 2120.0};
        const double startAngle = 125.0 * deg;
        const Point su = forward(startAngle);
        const Point sv = forward(startAngle + pi / 2.0);
        thinPaths.push_back({
            startCenter + su * 150.0 - sv * 150.0,
            startCenter + su * 150.0 + sv * 150.0,
            startCenter - su * 150.0 + sv * 150.0,
            startCenter - su * 150.0 - sv * 150.0,
            startCenter + su * 150.0 - sv * 150.0
        });
        Point p = startCenter + su * 150.0;
        double h = startAngle;
        Path intro{p};
        p = p + forward(h) * 260.0;
        intro.push_back(p);
        addArc(intro, p, h, 175.0, 175.0 * deg, 28);
        const Point invStart = p;
        const Point invEnd = p + forward(h) * 350.0;
        orientedZones.push_back({(invStart.x + invEnd.x) * 0.5, (invStart.y + invEnd.y) * 0.5, h, 350.0, 220.0});
        lightPaths.push_back({invStart, invEnd});
        paths.push_back(intro);
        p = invEnd;
        Path postInv{p};
        p = p + forward(h) * 140.0;
        postInv.push_back(p);
        addArc(postInv, p, h, 175.0, -110.0 * deg, 24);
        p = p + forward(h) * 220.0;
        postInv.push_back(p);
        addArc(postInv, p, h, 175.0, (pi / 2.0 - h > 0 ? 180.0 * deg : 170.0 * deg), 24);
        postInv.push_back({1080.0, hexY});
        paths.push_back(postInv);

        return {4000.0, 3000.0, {startCenter, startAngle},
                paths, thinPaths, lightPaths, {}, orientedZones,
                {{xLeft - 150.0, 1940.0, 300.0, 18.0},
                 {xLeft - 150.0, 2058.0, 300.0, 18.0},
                 {xLeft - 150.0, 2176.0, 300.0, 18.0}},
                {{xLeft - 150.0, 2400.0, 300.0, 300.0}},
                {{{xLeft, 2550.0}, pi / 2}}};
    }
    if (id == "hust90") {
        const Path path{
            {95, 220}, {345, 220}, {345, 440}, {565, 440}, {565, 220},
            {785, 220}, {785, 440}, {1005, 440}, {1005, 220}, {1265, 220}
        };
        return {1360, 660, {{155, 220}}, {path}, {}, {}, {}, {}, {}, {}, {{{1210, 220}, 0}}};
    }
    if (id == "gear") {
        Point pos{315, 360};
        double heading = 0;
        Path path{{95, 360}, pos};
        constexpr double deg = pi / 180.0;
        addArc(path, pos, heading, 18.2, -75 * deg, 24);
        addArc(path, pos, heading, 77.4, 150 * deg, 36);
        addArc(path, pos, heading, 19.8, -75 * deg, 24);
        addArc(path, pos, heading, 22.1, -75 * deg, 24);
        addArc(path, pos, heading, 82.1, 150 * deg, 36);
        addArc(path, pos, heading, 24.1, -75 * deg, 24);
        addArc(path, pos, heading, 18.2, -80 * deg, 24);
        addArc(path, pos, heading, 74.4, 160 * deg, 36);
        addArc(path, pos, heading, 28.6, -80 * deg, 24);
        const Point exitEnd = pos + forward(heading) * 260.0;
        path.push_back(exitEnd);
        const Point checkpoint = pos + forward(heading) * 200.0;
        return {1320, 720, {{155, 360}}, {path}, {}, {}, {}, {}, {}, {}, {{checkpoint, heading}}};
    }
    if (id == "bumps") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {1230, 310}}}, {}, {}, {}, {},
                {{560, 160, 18, 300}, {678, 160, 18, 300}, {796, 160, 18, 300}},
                {}, {{{1155, 310}, 0}}};
    }
    if (id == "hexagon") {
        constexpr double yc = 360.0;
        constexpr double hexW = 400.0;
        const double side = hexW / std::sqrt(3.0);
        const double halfSide = side * 0.5;
        std::vector<Path> paths{{{95, yc}, {350, yc}}, {{1550, yc}, {1800, yc}}};
        for (int k = 0; k < 3; ++k) {
            const double x0 = 350.0 + k * hexW;
            const double xm = x0 + hexW * 0.5;
            const double x1 = x0 + hexW;
            paths.push_back({
                {x0, yc - halfSide}, {xm, yc - side}, {x1, yc - halfSide},
                {x1, yc + halfSide}, {xm, yc + side}, {x0, yc + halfSide}, {x0, yc - halfSide}
            });
        }
        return {1900, 720, {{155, yc}}, paths, {}, {}, {}, {}, {}, {}, {{{1740, yc}, 0}}};
    }
    if (id == "invert") {
        return {1320, 620, {{155, 310}},
                {{{95, 310}, {460, 310}}, {{810, 310}, {1230, 310}}}, {},
                {{{460, 310}, {810, 310}}},
                {{460, 200, 350, 220}}, {}, {}, {}, {{{1155, 310}, 0}}};
    }
    if (id == "curve") {
        Path path{{95, 230}, {540, 230}};
        for (int i = 1; i <= 30; ++i) {
            const double angle = -pi / 2 + i * pi / 60;
            path.push_back(Point{540, 330} + forward(angle) * 100);
        }
        path.push_back({640, 557});
        return {1320, 620, {{155, 230}}, {path}, {}, {}, {}, {}, {}, {}, {{{640, 510}, pi / 2}}};
    }
    if (id == "corner") {
        const Point vertex{790, 205};
        const double exitAngle = 2 * pi / 3;
        return {1320, 620, {{155, 205}}, {{{95, 205}, vertex, vertex + forward(exitAngle) * 370}},
                {}, {}, {}, {}, {}, {}, {{vertex + forward(exitAngle) * 305, exitAngle}}};
    }
    if (id == "cross") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {1220, 310}}, {{715, 100}, {715, 510}}}, {}, {}, {}, {}, {}, {}, {}};
    }
    if (id == "gap") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {655, 310}}, {{755, 310}, {1220, 310}}}, {}, {}, {}, {}, {}, {}, {}};
    }
    if (id == "finish") {
        return {1320, 620, {{155, 310}}, {{{95, 310}, {820, 310}}}, {}, {}, {{820, 160, 400, 300}}, {}, {}, {}, {}};
    }
    return {1320, 620, {{155, 310}}, {{{95, 310}, {1230, 310}}}, {}, {}, {}, {}, {}, {}, {{{1155, 310}, 0}}};
}

double distanceSquared(Point point, Point start, Point end) {
    const Point segment = end - start;
    const double fraction = std::clamp(dot(point - start, segment) / dot(segment, segment), 0.0, 1.0);
    const Point offset = point - (start + segment * fraction);
    return dot(offset, offset);
}

bool isDark(Point point, const Track& track) {
    for (const auto& path : track.lightPaths) {
        for (std::size_t i = 1; i < path.size(); ++i) {
            if (distanceSquared(point, path[i - 1], path[i]) <= lineWidth * lineWidth / 4) return false;
        }
    }
    for (const auto& bump : track.speedBumps) {
        if (point.x >= bump.x && point.x <= bump.x + bump.width &&
            point.y >= bump.y && point.y <= bump.y + bump.height) return true;
    }
    for (const auto& zone : track.darkZones) {
        if (point.x >= zone.x && point.x <= zone.x + zone.width &&
            point.y >= zone.y && point.y <= zone.y + zone.height) return true;
    }
    for (const auto& oz : track.orientedZones) {
        const Point d = point - Point{oz.cx, oz.cy};
        if (std::abs(dot(d, forward(oz.angle))) <= oz.length * 0.5 &&
            std::abs(dot(d, forward(oz.angle + pi / 2))) <= oz.width * 0.5) return true;
    }
    const double borderRadiusSq = (boxBorderWidth * boxBorderWidth) / 4.0;
    for (const auto& path : track.thinPaths) {
        for (std::size_t i = 1; i < path.size(); ++i) {
            if (distanceSquared(point, path[i - 1], path[i]) <= borderRadiusSq) return true;
        }
    }
    for (const auto& box : track.boxes) {
        const Point tl{box.x, box.y};
        const Point tr{box.x + box.width, box.y};
        const Point bl{box.x, box.y + box.height};
        const Point br{box.x + box.width, box.y + box.height};
        if (distanceSquared(point, tl, tr) <= borderRadiusSq ||
            distanceSquared(point, bl, br) <= borderRadiusSq ||
            distanceSquared(point, tl, bl) <= borderRadiusSq ||
            distanceSquared(point, tr, br) <= borderRadiusSq) {
            return true;
        }
        if (point.x > box.x && point.x < box.x + box.width &&
            point.y > box.y && point.y < box.y + box.height) {
            return false;
        }
    }
    for (const auto& path : track.paths) {
        for (std::size_t i = 1; i < path.size(); ++i) {
            if (distanceSquared(point, path[i - 1], path[i]) <= lineWidth * lineWidth / 4) return true;
        }
    }
    return false;
}

void sampleSensors(const Pose& pose, const Track& track) {
    const Point center = pose.center + forward(pose.angle) * sensorAhead;
    const Point right = forward(pose.angle + pi / 2);
    for (std::size_t i = 0; i < sensorInputs.size(); ++i) {
        sensorInputs[i] = isDark(center + right * (static_cast<int>(i) - 2) * sensorSpacing, track);
    }
}

void sendCommand(const std::string& command) {
    for (const char c : command + '\n') Serial.input.push_back(c);
    loop();
}

void advancePose(Pose& pose, const RobotStatus& status) {
    const double dt = (LINE_PERIOD_US / 1000) / 1000.0;
    const double left = status.leftCommand * speedPerPwm;
    const double right = status.rightCommand * speedPerPwm;
    const double turn = (left - right) * dt / wheelTrack;
    pose.center = pose.center + forward(pose.angle + turn / 2) * ((left + right) * dt / 2);
    pose.angle += turn;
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
    std::cout << "],\"thinPaths\":[";
    for (std::size_t i = 0; i < track.thinPaths.size(); ++i) {
        if (i) std::cout << ',';
        std::cout << '[';
        for (std::size_t j = 0; j < track.thinPaths[i].size(); ++j) {
            if (j) std::cout << ',';
            writePoint(track.thinPaths[i][j]);
        }
        std::cout << ']';
    }
    std::cout << "],\"lightPaths\":[";
    for (std::size_t i = 0; i < track.lightPaths.size(); ++i) {
        if (i) std::cout << ',';
        std::cout << '[';
        for (std::size_t j = 0; j < track.lightPaths[i].size(); ++j) {
            if (j) std::cout << ',';
            writePoint(track.lightPaths[i][j]);
        }
        std::cout << ']';
    }
    std::cout << "],\"zones\":[";
    for (std::size_t i = 0; i < track.darkZones.size(); ++i) {
        if (i) std::cout << ',';
        const auto& zone = track.darkZones[i];
        std::cout << '[' << zone.x << ',' << zone.y << ',' << zone.width << ',' << zone.height << ']';
    }
    std::cout << "],\"orientedZones\":[";
    for (std::size_t i = 0; i < track.orientedZones.size(); ++i) {
        if (i) std::cout << ',';
        const auto& oz = track.orientedZones[i];
        std::cout << '[' << oz.cx << ',' << oz.cy << ',' << oz.angle << ',' << oz.length << ',' << oz.width << ']';
    }
    std::cout << "],\"bumps\":[";
    for (std::size_t i = 0; i < track.speedBumps.size(); ++i) {
        if (i) std::cout << ',';
        const auto& bump = track.speedBumps[i];
        std::cout << '[' << bump.x << ',' << bump.y << ',' << bump.width << ',' << bump.height << ']';
    }
    std::cout << "],\"boxes\":[";
    for (std::size_t i = 0; i < track.boxes.size(); ++i) {
        if (i) std::cout << ',';
        const auto& box = track.boxes[i];
        std::cout << '[' << box.x << ',' << box.y << ',' << box.width << ',' << box.height << ']';
    }
    std::cout << "],\"checkpoints\":[";
    for (std::size_t i = 0; i < track.checkpoints.size(); ++i) {
        if (i) std::cout << ',';
        const auto& checkpoint = track.checkpoints[i];
        std::cout << '[' << checkpoint.center.x << ',' << checkpoint.center.y << ',' << checkpoint.angle << ']';
    }
    std::cout << "]}";
}

void writeFrame(const Pose& pose, unsigned long ms, double distance) {
    const auto& status = modesStatus();
    std::cout << "{\"t\":" << ms << ",\"x\":" << pose.center.x << ",\"y\":" << pose.center.y
              << ",\"angle\":" << pose.angle << ",\"distance\":" << distance << ",\"bits\":\"";
    for (bool active : status.sensors.active) std::cout << active;
    std::cout << "\",\"line\":\"" << lineStateName(status.sensors.state) << "\",\"armed\":" << status.armed
              << ",\"running\":" << status.running << ",\"error\":" << status.error
              << ",\"left\":" << status.leftCommand << ",\"right\":" << status.rightCommand
              << ",\"bump\":" << (status.bumpActive ? 1 : 0)
              << ",\"gear\":" << (status.gearActive ? 1 : 0)
              << ",\"stop\":\"" << (status.running ? "" : status.stopReason) << "\"}";
}
}

FakeSerial Serial;
unsigned long micros() { return clockMs * 1000; }
unsigned long millis() { return clockMs; }
void pinMode(int, int) {}
void digitalWrite(int, int) {}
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
int gpio_set_level(gpio_num_t, unsigned int) { return 0; }

int main(int argc, char** argv) {
    if (argc != 1 && argc != 5 && argc != 7) return 2;
    std::cout << std::fixed;
    std::cout.precision(6);
    if (argc == 1) {
        std::cout << "{\"kp\":" << PID_KP << ",\"kd\":" << PID_KD << ",\"speed\":" << BASE_SPEED
                  << ",\"pivot\":" << LINE_PIVOT_PWM << ",\"bump\":" << LINE_BUMP_PWM
                  << ",\"maxSpeed\":" << MAX_SPEED << ",\"stepMs\":" << (LINE_PERIOD_US / 1000)
                  << ",\"runMs\":" << LINE_FOLLOW_MAX_RUN_MS << "}\n";
        return 0;
    }

    const Track track = makeTrack(argv[1]);
    Pose pose = track.start;
    setup();
    sendCommand("MODE LINE_FOLLOW");
    sendCommand(std::string("KP=") + argv[2]);
    sendCommand(std::string("KD=") + argv[3]);
    sendCommand(std::string("SPD=") + argv[4]);
    if (argc == 7) {
        sendCommand(std::string("PIVOT=") + argv[5]);
        sendCommand(std::string("BUMP=") + argv[6]);
    }
    sendCommand("ARM");
    sampleSensors(pose, track);
    for (unsigned int i = 0; i < LINE_START_VALID_SAMPLES; ++i) {
        clockMs += (LINE_PERIOD_US / 1000);
        loop();
    }
    sendCommand("GO");
    const unsigned long startedAt = clockMs;

    std::cout << "{\"track\":";
    writeTrack(track);
    double distance = 0;
    bool reached = false;
    std::cout << ",\"frames\":[";
    writeFrame(pose, 0, distance);
    while (modesStatus().running) {
        const Point previous = pose.center;
        advancePose(pose, modesStatus());
        const Point movement = pose.center - previous;
        distance += std::hypot(movement.x, movement.y);
        sampleSensors(pose, track);
        clockMs += (LINE_PERIOD_US / 1000);
        loop();
        if (modesStatus().running && !track.checkpoints.empty() &&
            crossedCheckpoint(previous, pose.center, track.checkpoints.back())) {
            reached = true;
            if (track.boxes.empty()) sendCommand("STOP");
        }
        std::cout << ',';
        writeFrame(pose, clockMs - startedAt, distance);
    }
    std::cout << "],\"checkpointReached\":" << reached << "}\n";
}
