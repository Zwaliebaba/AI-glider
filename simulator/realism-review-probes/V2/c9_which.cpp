#include "v2_harness.h"
#include "hooks.h"
int main() {
    const char *names[] = {"gnss", "baro", "airspeed", "compass"};
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double off : {0.2, 0.3}) {
        int failed[4] = {0}, notok[4] = {0};
        for (unsigned seed = 1; seed <= 5; ++seed) {
            g_h = Hooks{}; g_h.compass_offset[0] = g_h.compass_offset[1] = off;
            Flight f(seed); f.set_airframe(af); f.set_wind(2);
            Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(15);
            bool fl[4] = {false}, nk[4] = {false};
            auto look = [&](double seconds) { for (int i = 0; i < seconds * 50 && f.phase() == Phase::Flying; ++i) { f.advance(0.02); const Estimator &e = f.autopilot().estimator;
                for (int q = 0; q < 4; ++q) { if (e.sensor[q].failed) fl[q] = true; if (!estimator_sensor_ok(&e, (Sensor)q)) nk[q] = true; } } };
            look(60);
            c[ROLL] = c[YAW] = 0.35; f.set_channels(c);
            int guard = 0; while (f.autopilot().target.bank < radians(20) && guard++ < 500) f.advance(0.02);
            c[ROLL] = c[YAW] = 0; f.set_channels(c); look(68);
            for (int q = 0; q < 4; ++q) { failed[q] += fl[q]; notok[q] += nk[q]; }
        }
        std::printf("%s offset %.1f: ", af == Airframe::Span50 ? "50cm" : "ES", off);
        for (int q = 0; q < 4; ++q) std::printf("%s failed-for-good %d/5, not ok at some time %d/5; ", names[q], failed[q], notok[q]);
        std::printf("\n");
    }
}
