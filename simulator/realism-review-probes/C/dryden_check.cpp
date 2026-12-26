// Probe C2: checks that the patched Dryden model delivers the intensities, scales and spectra of
// MIL-F-8785C. Links against the PATCHED copies. Output: CSV every 10 ms.
//   dryden_check model W seconds seed plane height
#include <cstdio>
#include <cstdlib>

#include "flight.h"

int main(int count, char **arguments) {
    if (count < 7) return 2;
    const int model = std::atoi(arguments[1]);
    const double mean = std::atof(arguments[2]), seconds = std::atof(arguments[3]);
    const unsigned seed = static_cast<unsigned>(std::atoi(arguments[4]));
    const double climb_to = std::atof(arguments[6]);
    Flight f(seed);
    f.patch.wind_model = model;
    f.set_airframe(std::atoi(arguments[5]) == 1 ? Airframe::EasyStar : Airframe::Span50);
    f.set_wind(mean);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(3);
    c[ARM] = 1;
    f.set_channels(c);
    f.advance(0.1);
    f.launch();
    while (f.height() < climb_to && f.seconds_flown() < 120 && f.phase() == Phase::Flying) {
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
    std::printf("t,gust_north,gust_east,gust_down,height,airspeed,p_gust,sigma_u,sigma_w,L_u,L_w,V\n");
    for (int i = 0; i < seconds * 100; ++i) {
        f.advance(0.01);
        const Vec3 g = f.gust();
        std::printf("%.2f,%.5f,%.5f,%.5f,%.3f,%.3f,%.5f,%.4f,%.4f,%.2f,%.2f,%.3f\n", i * 0.01, g.x, g.y, g.z, f.height(),
                    f.airspeed(), f.gust_rates().x, f.dryden_sigma_u, f.dryden_sigma_w, f.dryden_Lu, f.dryden_Lw, f.dryden_V);
        if (f.phase() != Phase::Flying) break;
    }
    return 0;
}
