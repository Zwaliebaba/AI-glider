// Verifier 3, claim 1: per-seed detail at small wind, stock library.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
int main(int argc, char **argv) {
    const double w = argc > 1 ? std::atof(argv[1]) : 0.1;
    const Airframe a = argc > 2 && argv[2][0] == 'e' ? Airframe::EasyStar : Airframe::Span50;
    for (unsigned seed = 1; seed <= 12; ++seed) {
        Flight f(seed);
        f.set_airframe(a);
        f.set_wind(w);
        f.set_channels(neutral());
        f.advance(1);
        f.launch();
        double hmax = 0, vmin = 1e9, bankmax = 0, amax = 0, bank_at_vmin = 0, lb = 0, lp = 0;
        while (f.phase() == Phase::Flying && f.seconds_flown() < 60) {
            f.advance(0.001);
            if (f.phase() != Phase::Flying) break;
            const AircraftState &s = f.aircraft().state;
            const double bank = rad_to_deg(quat_roll(s.attitude));
            lb = bank; lp = rad_to_deg(quat_pitch(s.attitude));
            hmax = std::max(hmax, f.height());
            if (f.seconds_flown() > 0.3 && f.airspeed() < vmin) { vmin = f.airspeed(); bank_at_vmin = bank; }
            bankmax = std::max(bankmax, std::fabs(bank));
            const Vec3 air = quat_unrotate(s.attitude, vec3_sub(s.velocity, f.wind()));
            if (f.seconds_flown() > 0.3) amax = std::max(amax, rad_to_deg(std::atan2(air.z, air.x)));
        }
        std::printf("wind %.1f seed %2u: %-7s dist=%6.2f sink=%.3f t=%.2f hmax=%.2f vmin=%.3f bank@vmin=%7.3f bankmax=%6.2f bank_td=%7.2f pitch_td=%6.2f body-alpha-max=%5.2f\n", w, seed,
                    f.phase() == Phase::Landed ? "LANDED" : "CRASHED", f.touchdown().distance, f.touchdown().sink, f.seconds_flown(), hmax, vmin, bank_at_vmin, bankmax, lb, lp, amax);
    }
}
