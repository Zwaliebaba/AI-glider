// Claim 8: a fixed scale error of the airspeed reading (pressure times gain, from power-up).
#include <cstdlib>
#include <cstring>
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    if (argc > 1 && !std::strcmp(argv[1], "power")) {
        for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
            double base = 0;
            for (double speed_err : {0.0, -0.156, -0.05, -0.10}) {
                Stat power, share;
                for (unsigned seed = 1; seed <= 5; ++seed) {
                    g_h = Hooks{}; g_h.airspeed_gain = (1 + speed_err) * (1 + speed_err);
                    Flight f(seed); f.set_airframe(af); f.set_wind(0);
                    Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(20);
                    const double e0 = f.aircraft().state.energy_used; Stat v;
                    for (int i = 0; i < 60 * 50; ++i) { f.advance(0.02); v.add(f.airspeed()); }
                    power.add((f.aircraft().state.energy_used - e0) / 60); share.add(v.mean() / cruise(f));
                }
                if (speed_err == 0) base = power.mean();
                std::printf("%s reading %+.1f %% of speed: true speed %.3f of cruise, electrical power level %.2f W (%+.0f %%)\n", af == Airframe::Span50 ? "50cm" : "ES  ",
                    100 * speed_err, share.mean(), power.mean(), 100 * (power.mean() / base - 1));
            }
        }
        return 0;
    }
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double speed_err : {0.05, 0.10, 0.15, 0.20, -0.156}) {
        g_h = Hooks{}; g_h.airspeed_gain = (1 + speed_err) * (1 + speed_err);
        char label[64]; std::snprintf(label, sizeof label, "airspeed reads %+.1f %% of speed", 100 * speed_err);
        holds15(label, af, [](Flight &) {});
    }
}
