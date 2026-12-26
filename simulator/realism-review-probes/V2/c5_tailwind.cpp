// Claim 5: the airspeed tube written off after a throw with the tail to the wind, or after the glider was
// carried tail to wind and then turned. Unpatched library: set_wind(-W) blows from the south (the code
// multiplies profile and gust kicks by the signed mean wind), so the fixed northward throw is downwind.
//   mode D: wind from behind the whole time (throw downwind)
//   mode T: tail to wind for `carry` s (after 3 s for alignment), then set_wind(+W) (= the pilot turns), throw `wait` s later
#include <cstdlib>
#include "v2_harness.h"
struct R { bool failed3 = false, failed_later = false; double fail_time = -1; };
static void prep(Flight &f, double wind, char mode, double carry, double wait) {
    Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_wind(mode == 'N' ? wind : -wind);
    f.set_channels(c); f.advance(3);
    if (mode == 'T') { f.advance(carry); f.set_wind(wind); f.advance(wait); }
    c[ARM] = 1; f.set_channels(c); f.advance(0.1);
}
int main(int argc, char **argv) {
    const char mode = argc > 1 ? argv[1][0] : 'D';
    const double carry = argc > 2 ? atof(argv[2]) : 5, wait = argc > 3 ? atof(argv[3]) : 0.5;
    const int seeds = argc > 4 ? atoi(argv[4]) : 20;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double wind : {2.0, 3.0, 4.0, 5.0, 6.0}) {
        int lost3 = 0, lost_hand = 0, lost60 = 0, crashed = 0;
        for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
            Flight f(seed); f.set_airframe(af);
            prep(f, wind, mode, carry, wait);
            const bool in_hand = f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed;
            f.launch();
            Channels c{}; c[ARM] = 1; c[AUTOPILOT] = -1;
            bool at3 = false;
            for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
                const AircraftState &s = f.aircraft().state;
                c[THROTTLE] = 0.5;
                c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
                c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
                if (f.height() > 30) c[THROTTLE] = -0.2;
                f.set_channels(c); f.advance(0.02);
                if (i == 3 * 50) at3 = f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed;
            }
            const bool at60 = f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed;
            lost_hand += in_hand; lost3 += at3; lost60 += at60; crashed += f.phase() == Phase::Crashed;
        }
        std::printf("mode %c carry %.0f s wait %.1f s %s W10=%.0f: tube failed already in the hand %d/%d, within 3 s of the throw %d/%d, within 60 s %d/%d (crashed in manual climb %d)\n",
            mode, carry, wait, af == Airframe::Span50 ? "50cm" : "ES  ", wind, lost_hand, seeds, lost3, seeds, lost60, seeds, crashed);
    }
}
