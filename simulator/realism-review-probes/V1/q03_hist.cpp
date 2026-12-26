// Verifier 1: time history of the autopilot holding height in wind (same start as autopilot_test "holds").
// usage: q03_hist airframe(0=50cm,1=EasyStar) wind seed seconds [print_every_n]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"

static Channels sticks_after_climb(Flight &flight) {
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

int main(int n, char **v) {
    const int airframe = n > 1 ? atoi(v[1]) : 0;
    const double wind = n > 2 ? atof(v[2]) : 0;
    const unsigned seed = n > 3 ? static_cast<unsigned>(atoi(v[3])) : 1;
    const double seconds = n > 4 ? atof(v[4]) : 75;
    const int every = n > 5 ? atoi(v[5]) : 1;
    Flight f(seed);
    f.set_airframe(airframe ? Airframe::EasyStar : Airframe::Span50);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    std::printf("# climb took %.1f s, height %.1f\n", f.seconds_flown(), f.height());
    std::printf("t,height,airspeed,bank,pitch,p,r,rudder,elevator,throttle,mode,phase\n");
    const double t0 = f.seconds_flown();
    double lowest_h = 1e9, max_bank = 0, min_v = 1e9, max_v = 0; double sum_thr = 0; long cnt = 0;
    for (int i = 0; i < seconds * 50 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.02);
        const AircraftState &s = f.aircraft().state;
        const double bank = rad_to_deg(quat_roll(s.attitude));
        if (i % every == 0)
            std::printf("%.2f,%.2f,%.2f,%.1f,%.1f,%.3f,%.3f,%.2f,%.2f,%.3f,%d,%d\n", f.seconds_flown() - t0, f.height(), f.airspeed(), bank,
                        rad_to_deg(quat_pitch(s.attitude)), s.rates.x, s.rates.z, rad_to_deg(f.controls().rudder),
                        rad_to_deg(f.controls().elevator), f.controls().throttle, static_cast<int>(f.supervisor().mode), static_cast<int>(f.phase()));
        if (f.seconds_flown() - t0 > 15) {
            lowest_h = std::min(lowest_h, f.height()); max_bank = std::max(max_bank, std::fabs(bank));
            min_v = std::min(min_v, f.airspeed()); max_v = std::max(max_v, f.airspeed()); sum_thr += f.controls().throttle; ++cnt;
        }
    }
    std::printf("# after 15 s: lowest height %.1f, largest bank %.1f, speed %.2f..%.2f, mean throttle %.3f, phase %d\n", lowest_h, max_bank, min_v, max_v,
                cnt ? sum_thr / cnt : 0, static_cast<int>(f.phase()));
}
