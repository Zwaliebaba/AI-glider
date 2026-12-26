// Claim 5, consequence: flights in which the tube was written off after "carried tail to wind, turned, thrown
// into the wind" (unpatched library, set_wind(-W) then set_wind(+W)). Then the level part of holds().
#include <cstdlib>
#include "v2_harness.h"
int main(int argc, char **argv) {
    const double wind = argc > 1 ? atof(argv[1]) : 4; const int seeds = argc > 2 ? atoi(argv[2]) : 40;
    const double carry = 2, wait = argc > 3 ? atof(argv[3]) : 0;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
        Flight f(seed); f.set_airframe(af);
        Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_wind(-wind); f.set_channels(c); f.advance(3 + carry); f.set_wind(wind); f.advance(wait);
        c[ARM] = 1; f.set_channels(c); f.advance(0.1);
        f.launch();
        while (f.height() < 30 && f.seconds_flown() < 60 && f.phase() == Phase::Flying) {
            const AircraftState &s = f.aircraft().state;
            c[THROTTLE] = 0.5;
            c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
            c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
            f.set_channels(c); f.advance(0.02);
        }
        const bool failed = f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed;
        if (!failed) continue;
        c[YAW] = c[PITCH] = 0; c[THROTTLE] = -0.2; c[AUTOPILOT] = 1; f.set_channels(c); f.advance(0.1);
        const bool engaged = f.supervisor().mode == MODE_AUTOPILOT;
        f.advance(15);
        const double target = f.autopilot().target.height;
        double fastest = 0, believed = 0, lowest = 1e9, thr = 0; int n = 0;
        for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
            f.advance(0.02);
            if (f.airspeed() > fastest) { fastest = f.airspeed(); believed = estimator_airspeed_now(&f.autopilot().estimator); }
            lowest = std::min(lowest, height_h(f) - target); thr += f.controls().throttle; ++n;
        }
        std::printf("%s W10=%.0f seed %u: tube written off; autopilot engaged %d; fastest true airspeed %.1f m/s (%.2f of cruise) while believing %.1f; lowest height %.1f m against target; mean throttle %.2f; wind estimate north %.2f (true about %.1f); end %s mode %d status %d\n",
            af == Airframe::Span50 ? "50cm" : "ES  ", wind, seed, engaged, fastest, fastest / cruise(f), believed, lowest, n ? thr / n : 0, (double)f.autopilot().estimator.state.wind_north, f.wind().x,
            f.phase() == Phase::Flying ? "flying" : f.phase() == Phase::Landed ? "landed" : "crashed", (int)f.supervisor().mode, (int)f.autopilot().status);
    }
}
