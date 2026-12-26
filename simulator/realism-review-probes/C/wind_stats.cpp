// Probe C1: statistics of the repository's gusts. Links against the UNPATCHED library.
// Prints the gust (wind minus the logarithmic mean profile) every 10 ms as CSV.
//   wind_stats hand W seconds seed       : glider in the pilot's hand, 1.8 m
//   wind_stats fly  W seconds seed plane : under the autopilot at about 30 m (plane 0: 50 cm, 1: EasyStar)
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "flight.h"

static Vec3 mean_profile(double mean, double height) {
    const double h = std::max(0.5, height);
    return vec3(-mean * std::log(h / 0.03) / std::log(10 / 0.03), 0, 0);
}

int main(int count, char **arguments) {
    if (count < 5) return 2;
    const bool fly = std::strcmp(arguments[1], "fly") == 0;
    const double mean = std::atof(arguments[2]), seconds = std::atof(arguments[3]);
    const unsigned seed = static_cast<unsigned>(std::atoi(arguments[4]));
    Flight f(seed);
    if (fly && count > 5 && std::atoi(arguments[5]) == 1) f.set_airframe(Airframe::EasyStar);
    f.set_wind(mean);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(20);  // lets the gusts reach their steady state (ten time constants)
    if (fly) {
        // As sticks_after_climb() in autopilot_test.cpp.
        c[ARM] = 1;
        f.set_channels(c);
        f.advance(0.1);
        f.launch();
        while (f.height() < 30 && f.seconds_flown() < 60 && f.phase() == Phase::Flying) {
            const AircraftState &s = f.aircraft().state;
            c[THROTTLE] = 0.5;
            c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
            c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
            f.set_channels(c);
            f.advance(0.02);
        }
        c[YAW] = c[PITCH] = 0;
        c[THROTTLE] = -0.2;
        c[AUTOPILOT] = 1;
        f.set_channels(c);
        f.advance(15);
    }
    std::printf("t,gust_north,gust_east,gust_down,height,airspeed\n");
    for (int i = 0; i < seconds * 100; ++i) {
        f.advance(0.01);
        const Vec3 g = vec3_sub(f.wind(), mean_profile(mean, f.height()));
        std::printf("%.2f,%.5f,%.5f,%.5f,%.3f,%.3f\n", i * 0.01, g.x, g.y, g.z, f.height(), f.airspeed());
        if (fly && f.phase() != Phase::Flying) break;
    }
    return 0;
}
