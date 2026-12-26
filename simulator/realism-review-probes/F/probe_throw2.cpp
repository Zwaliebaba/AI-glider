// D8: time history of the hands-off throw of the 50 cm glider, calm against 0.3 m/s of wind. Repository library.
//   probe_throw2 <a50|es> <wind> <seed>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"

int main(int, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    Flight f(static_cast<unsigned>(std::atoi(arguments[3])));
    f.set_airframe(airframe);
    f.set_wind(std::atof(arguments[2]));
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(1);
    f.launch();
    std::printf("%s wind %s seed %s\n   t  airspeed alpha_deg pitch_deg bank_deg height sink  elevator_deg rudder_deg mode\n", arguments[1], arguments[2], arguments[3]);
    double alpha_max = -1e9, speed_min = 1e9;
    for (int i = 0; i < 200 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.1);
        const AircraftState &s = f.aircraft().state;
        const Vec3 air = quat_unrotate(s.attitude, vec3_sub(s.velocity, f.wind()));
        const double alpha = rad_to_deg(std::atan2(air.z, air.x));
        if (f.seconds_flown() > 0.35 && f.phase() == Phase::Flying) {
            alpha_max = std::max(alpha_max, alpha);
            speed_min = std::min(speed_min, vec3_norm(air));
        }
        if (i % 2 == 1 || f.phase() != Phase::Flying)
            std::printf("%4.1f %7.2f %8.2f %8.1f %8.1f %6.2f %5.2f %8.2f %8.2f %d\n", f.seconds_flown(), vec3_norm(air), alpha,
                        rad_to_deg(quat_pitch(s.attitude)), rad_to_deg(quat_roll(s.attitude)), f.height(), s.velocity.z,
                        rad_to_deg(f.controls().elevator), rad_to_deg(f.controls().rudder), static_cast<int>(f.supervisor().mode));
    }
    std::printf("result %s; largest body angle of attack %.2f deg (wing stalls at %.2f deg body), lowest airspeed %.2f m/s\n",
                f.phase() == Phase::Landed ? "landed" : f.phase() == Phase::Crashed ? "crashed" : "flying", alpha_max,
                rad_to_deg(f.aircraft().config.max_lift / (2 * SIM_PI / (1 + 2 / (f.aircraft().config.span / f.aircraft().config.chord)))) - 4 - 2, speed_min);
    return 0;
}
