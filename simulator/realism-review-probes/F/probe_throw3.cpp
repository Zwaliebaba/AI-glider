// D8: the calm hands-off throw against launch speed (deterministic: without wind the seed changes nothing).
// Patched copies, which expose the launch speed. Prints the state at touchdown and the stall at the top.
//   probe_throw3 <a50|es>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include "flight.h"
#include "extras_F.h"

int main(int, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    std::printf("%s, calm, seed 1\n launch m/s | result | s in air | distance m | touchdown: sink m/s, airspeed m/s, pitch deg | top of the zoom: height m, lowest airspeed m/s, largest body alpha deg | largest sink m/s\n", arguments[1]);
    for (double speed = 5.0; speed <= 10.01; speed += 0.5) {
        g_world = world_extras_default();
        g_world.launch_speed = speed;
        Flight f(1);
        f.set_airframe(airframe);
        Channels c{};
        c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_channels(c);
        f.advance(1);
        f.launch();
        double top = 0, slowest = 1e9, alpha_max = -1e9, sink_max = -1e9, last_speed = 0, last_pitch = 0;
        while (f.phase() == Phase::Flying && f.seconds_flown() < 30) {
            f.advance(0.001);
            if (f.phase() != Phase::Flying) break;
            const AircraftState &s = f.aircraft().state;
            const Vec3 air = quat_unrotate(s.attitude, s.velocity);
            last_speed = vec3_norm(air), last_pitch = rad_to_deg(quat_pitch(s.attitude));
            sink_max = std::max(sink_max, s.velocity.z);
            if (f.seconds_flown() > 0.35) {
                top = std::max(top, f.height());
                slowest = std::min(slowest, last_speed);
                alpha_max = std::max(alpha_max, rad_to_deg(std::atan2(air.z, air.x)));
            }
        }
        std::printf(" %9.1f | %-7s | %5.2f | %5.1f | %5.2f %5.2f %6.1f | %5.2f %5.2f %5.2f | %5.2f\n", speed,
                    f.phase() == Phase::Landed ? "landed" : "crashed", f.seconds_flown(), f.touchdown().distance, f.touchdown().sink,
                    last_speed, last_pitch, top, slowest, alpha_max, sink_max);
    }
    return 0;
}
