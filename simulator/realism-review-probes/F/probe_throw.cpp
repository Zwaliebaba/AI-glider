// D8: hands-off throw against launch speed and wind, 30 seeds each. Linked against the patched copies
// (flight_F.cpp exposes the launch speed, which flight.cpp fixes at 7.5 m/s).
//   probe_throw <a50|es>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>
#include "flight.h"
#include "extras_F.h"

int main(int, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    const double speeds[] = {5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 9.0}, winds[] = {0, 0.3, 1, 2, 4};
    std::printf("%s: share of 30 hands-off throws that end as \"landed\" (median distance, m); 8..30 m is the test's band\n launch m/s", arguments[1]);
    for (const double wind : winds) std::printf(" | wind %3.1f     ", wind);
    std::printf("\n");
    for (const double speed : speeds) {
        g_world = world_extras_default();
        g_world.launch_speed = speed;
        std::printf(" %9.1f", speed);
        for (const double wind : winds) {
            int landed = 0;
            std::vector<double> distance;
            for (unsigned seed = 1; seed <= 30; ++seed) {
                Flight f(seed);
                f.set_airframe(airframe);
                f.set_wind(wind);
                Channels c{};
                c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
                f.set_channels(c);
                f.advance(1);
                f.launch();
                f.advance(20);
                landed += f.phase() == Phase::Landed;
                distance.push_back(f.touchdown().distance);
            }
            std::sort(distance.begin(), distance.end());
            std::printf(" | %3.0f%% (%5.1f)", 100.0 * landed / 30, distance[15]);
        }
        std::printf("\n");
    }
    return 0;
}
