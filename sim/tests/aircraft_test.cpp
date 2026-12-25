// Checks the flight model against physics and against sizing/sizing.py.
#include <cmath>
#include <cstdio>
#include <functional>
#include <utility>

#include "sim/aircraft.h"

using namespace sim;

namespace {

int failures = 0;

void between(const char* what, double value, double low, double high) {
    const bool ok = value >= low && value <= high;
    if (!ok) ++failures;
    std::printf("  %-4s %-46s %8.3f  [%g, %g]\n", ok ? "ok" : "FAIL", what, value, low, high);
}

Aircraft launch(double speed = 7, double bank = 0) {
    Aircraft a;
    a.state().velocity = {speed, 0, 0};
    a.state().attitude = Quat::fromEuler(deg(bank), 0, 0);
    return a;
}

void fly(Aircraft& a, Controls c, double seconds, Vec3 wind = {}, double dt = 0.002) {
    const long steps = std::lround(seconds / dt);
    for (long i = 0; i < steps; ++i) a.step(c, wind, dt);
}

double airspeed(const Aircraft& a) { return norm(a.state().velocity); }

void glideMatchesSizing() {
    Aircraft a = launch();
    fly(a, {}, 60);
    const Vec3 v = a.state().velocity;
    between("trim airspeed, m/s", airspeed(a), 6.6, 7.2);
    between("glide ratio (sizing: 8.2 to 11.4)", std::hypot(v.x, v.y) / v.z, 8.2, 11.4);
    between("roll stays zero by symmetry, deg", std::abs(toDeg(a.state().attitude.roll())), 0, 0.01);
}

void levelsItself() {
    Aircraft a = launch(7, 45);
    fly(a, {}, 30);
    between("bank 30 s after a 45 deg upset, deg", std::abs(toDeg(a.state().attitude.roll())), 0, 1);
}

void rudderTurns() {
    Aircraft right = launch(), left = launch();
    fly(right, {0, deg(2), 0}, 5);
    fly(left, {0, deg(-2), 0}, 5);
    between("right rudder banks right, deg", toDeg(right.state().attitude.roll()), 5, 60);
    between("left turn mirrors right turn, m",
            std::abs(left.state().position.y + right.state().position.y), 0, 1e-6);
}

// The supervisor will hold a small fixed rudder angle if the flight computer stops.
void fixedRudderFailsafe() {
    Aircraft gentle = launch(), steep = launch();
    fly(gentle, {0, deg(1), 0}, 60);
    fly(steep, {0, deg(5), 0}, 60);
    between("1 deg rudder: bank, deg", toDeg(gentle.state().attitude.roll()), 3, 15);
    between("1 deg rudder: airspeed, m/s", airspeed(gentle), 6, 9);
    between("5 deg rudder: spiral dive airspeed, m/s", airspeed(steep), 12, 30);
}

void fullThrottleClimbs() {
    Aircraft a = launch();
    fly(a, {0, 0, 1}, 40);
    between("full-throttle climb rate, m/s", -a.state().velocity.z, 2.0, 4.0);
    between("full-throttle power (sizing: 11 to 18), W", a.power(1, airspeed(a)), 11, 18);
}

void glidingNeverGainsEnergy() {
    Aircraft a = launch(9, 30);
    const auto energy = [&] {
        const State& s = a.state();
        const Vec3 I = a.config().inertia, w = s.rates;
        return a.config().mass * (kGravity * s.altitude() + 0.5 * dot(s.velocity, s.velocity)) +
               0.5 * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
    };
    double worst = -1e9, previous = energy();
    for (int i = 0; i < 15000; ++i) {
        a.step({deg(8 * std::sin(i * 0.004)), deg(4 * std::cos(i * 0.003)), 0}, {}, 0.002);
        const double now = energy();
        worst = std::fmax(worst, now - previous);
        previous = now;
    }
    between("largest energy gain per step, uJ", worst * 1e6, -1e9, 0);
}

void windOnlyShiftsTheTrack() {
    const Vec3 wind{-3, 2, 0};
    Aircraft still = launch(), windy = launch();
    windy.state().velocity += wind;
    const Controls c{0, deg(1), 0.3};
    fly(still, c, 20);
    fly(windy, c, 20, wind);
    between("track error after removing wind drift, m",
            norm(windy.state().position - still.state().position - wind * 20), 0, 1e-6);
}

void stepSizeIsSmallEnough() {
    Aircraft coarse = launch(7, 15), fine = launch(7, 15);
    fly(coarse, {}, 20, {}, 0.002);
    fly(fine, {}, 20, {}, 0.0005);
    between("2 ms against 0.5 ms step after 20 s, m",
            norm(coarse.state().position - fine.state().position), 0, 0.01);
}

}  // namespace

int main() {
    const std::pair<const char*, std::function<void()>> tests[] = {
        {"glide matches sizing", glideMatchesSizing},
        {"levels itself", levelsItself},
        {"rudder turns", rudderTurns},
        {"fixed rudder failsafe", fixedRudderFailsafe},
        {"full throttle climbs", fullThrottleClimbs},
        {"gliding never gains energy", glidingNeverGainsEnergy},
        {"wind only shifts the track", windOnlyShiftsTheTrack},
        {"step size is small enough", stepSizeIsSmallEnough},
    };
    for (const auto& [name, run] : tests) {
        std::printf("%s\n", name);
        run();
    }
    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
