// D6/D9: where the steep banks in stronger gusts come from. Flies autopilot_test's broken-sensor scenario
// (wind 2 m/s, seed 11) or its level hold with only the gust intensity scaled, and prints a time history.
//   probe_gust <a50|es> <gust scale> <fault 0 none|2 airspeed> <wind>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"
#include "extras_F.h"

static Channels sticks_after_climb(Flight &flight) {  // copied from autopilot_test.cpp
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    while (flight.height() < 30 && flight.seconds_flown() < 60 && flight.phase() == Phase::Flying) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = 0.5;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
    }
    c[YAW] = c[PITCH] = 0;
    c[THROTTLE] = -0.2;
    c[AUTOPILOT] = 1;
    return c;
}

int main(int, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    g_world = world_extras_default();
    g_world.gust_scale = std::atof(arguments[2]);
    const int fault = std::atoi(arguments[3]);
    Flight f(11);
    f.set_airframe(airframe);
    f.set_wind(std::atof(arguments[4]));
    const Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    f.set_fault(static_cast<Fault>(fault));
    std::printf("%s gust x%s fault %d wind %s\n    t airspeed est_speed bank est_bank target_bank pitch height rudder_deg aileron_deg elev_deg throttle mode gust_xyz\n", arguments[1], arguments[2], fault, arguments[4]);
    double worst = 0, t_worst = 0;
    for (int i = 0; i < 3000 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.02);
        const AircraftState &s = f.aircraft().state;
        const Estimator &e = f.autopilot().estimator;
        const double bank = rad_to_deg(quat_roll(s.attitude));
        if (std::fabs(bank) > worst) worst = std::fabs(bank), t_worst = i * 0.02;
        if (i % 100 == 0 || (std::fabs(bank) > 15 && i % 10 == 0) || (arguments[5] && i * 0.02 > std::atof(arguments[5]) && i * 0.02 < std::atof(arguments[5]) + 3 && i % 10 == 0)) {
            const Vec3 w = f.wind();
            std::printf("%5.1f %7.2f %7.2f %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f %5.2f %d  %5.2f %5.2f %5.2f\n", i * 0.02, f.airspeed(),
                        static_cast<double>(estimator_airspeed_now(&e)), bank, rad_to_deg(static_cast<double>(e.roll)),
                        rad_to_deg(static_cast<double>(f.autopilot().target.bank)), rad_to_deg(quat_pitch(s.attitude)), f.height(),
                        rad_to_deg(f.controls().rudder), rad_to_deg(f.controls().aileron), rad_to_deg(f.controls().elevator), f.controls().throttle,
                        static_cast<int>(f.supervisor().mode), w.x, w.y, w.z);
        }
    }
    std::printf("largest bank %.1f deg at %.1f s; phase %d\n", worst, t_worst, static_cast<int>(f.phase()));
    return 0;
}
