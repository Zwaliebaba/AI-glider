// Flies low between obstacles, for the test and the study of the obstacle avoidance.
#pragma once

#include <algorithm>
#include <vector>

#include "fly.h"

constexpr float kLow = 12;  // m, below the tops of the trees

// A big empty field with a route around it, so that woods fit in.
inline Mission wood_mission() {
    Mission m{};
    const Waypoint route[] = {{{240, -90}, kLow}, {{240, 90}, kLow}, {{60, 90}, kLow}, {{60, -90}, kLow}};
    const GroundPoint area[] = {{310, -160}, {310, 160}, {-60, 160}, {-60, -160}};
    m.route_count = 4;
    std::copy(std::begin(route), std::end(route), m.route);
    m.area_count = 4;
    std::copy(std::begin(area), std::end(area), m.area);
    m.home = {{150, 0}, 30};
    return m;
}

// On the route at low height, before any obstacle stands there.
inline Flight low_on_route(Airframe airframe, double wind, unsigned seed, Channels &sticks, const CameraQuality *camera) {
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_mission(wood_mission());
    f.set_wind(wind);
    if (camera) f.camera().set_quality(*camera);
    f.set_camera(camera != nullptr);
    sticks = sticks_after_climb(f);
    sticks[TASK] = 1;
    f.set_channels(sticks);
    f.advance(35);
    return f;
}

// Leaves out what already stands around the glider.
inline std::vector<Obstacle> away_from(const Flight &f, std::vector<Obstacle> obstacles, double distance = 45) {
    const Vec3 p = f.aircraft().state.position;
    std::erase_if(obstacles, [&](const Obstacle &o) { return std::hypot(o.north - p.x, o.east - p.y) < distance; });
    return obstacles;
}

struct LowFlight {
    double seconds = 0;
    double metres = 0;
    bool hit = false;       // an obstacle
    bool crashed = false;   // on the ground
    int detours = 0;
    int reached = 0;        // waypoints
    double least_room = 1e9;  // m to the border
};

inline LowFlight fly_low(Flight &f, double seconds) {
    LowFlight log;
    bool detour = false;
    int point = f.autopilot().next_point;
    while (log.seconds < seconds && f.phase() == Phase::Flying) {
        f.advance(0.02);
        log.seconds += 0.02;
        const Vec3 v = f.aircraft().state.velocity, p = f.aircraft().state.position;
        log.metres += 0.02 * std::hypot(v.x, v.y);
        const Autopilot &a = f.autopilot();
        if (a.detour.needed && !detour) ++log.detours;
        detour = a.detour.needed;
        if (a.next_point != point) ++log.reached;
        point = a.next_point;
        const GroundPoint at{static_cast<float>(p.x), static_cast<float>(p.y)};
        log.least_room = std::min(log.least_room, static_cast<double>(area_room(&a.mission, at)));
    }
    log.hit = f.touchdown().in_the_air;
    log.crashed = f.phase() != Phase::Flying && !log.hit;
    return log;
}

// Straight and level at a long row of trees. The angle is 0 for head-on.
inline Flight at_a_row(Airframe airframe, double wind, unsigned seed, const CameraQuality *camera, double angle, Channels &sticks,
                       double distance = 90) {
    Flight f = low_on_route(airframe, wind, seed, sticks, camera);
    sticks[TASK] = 0;
    f.set_channels(sticks);
    f.advance(8);
    const Vec3 p = f.aircraft().state.position, v = f.aircraft().state.velocity;
    const double course = std::atan2(v.y, v.x), along = course + deg_to_rad(90 + angle);
    Noise noise(seed + 77);
    std::vector<Obstacle> row;
    for (double at = -120; at <= 120; at += 8) {
        const double height = noise.uniform(13, 18);
        row.push_back({Obstacle::Kind::Tree, p.x + distance * std::cos(course) + at * std::cos(along) + noise(0.5),
                       p.y + distance * std::sin(course) + at * std::sin(along) + noise(0.5), height, 0.27 * height});
    }
    f.set_obstacles(row);
    return f;
}
