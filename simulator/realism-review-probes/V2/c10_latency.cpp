// Claim 10: the simulator's own latency from a gyro reading to a changed servo command.
// A roll-gyro step of 20 deg/s is injected into the readings from simulator time T on (own patched sensors.cpp);
// the first millisecond at which the commanded rudder differs from an identical run without the step is found.
#include <vector>
#include "v2_harness.h"
#include "hooks.h"
static std::vector<double> run(std::uint32_t step_at, std::uint32_t *t0) {
    g_h = Hooks{};
    Flight f(1); f.set_airframe(Airframe::Span50); f.set_wind(0);
    Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(5);
    const std::uint32_t base = (f.now_ms() / 20 + 1) * 20;   // a multiple of 20 ms
    while (f.now_ms() < base) f.advance(0.001);
    *t0 = base;
    if (step_at != 0xffffffffu) { g_h.start_ms = base + step_at; g_h.gyro_step[0] = deg_to_rad(20); }
    std::vector<double> out;
    for (int i = 0; i < 60; ++i) { f.advance(0.001); out.push_back(f.wanted().rudder); }
    return out;
}
int main() {
    std::uint32_t t0;
    const std::vector<double> ref = run(0xffffffffu, &t0);
    for (std::uint32_t k = 1; k <= 10; ++k) {
        const std::vector<double> r = run(k, &t0);
        int first = -1;
        for (int i = 0; i < 60; ++i) if (r[i] != ref[i]) { first = i + 1; break; }
        std::printf("gyro reading changes from ms %2u (after a multiple of 20 ms): commanded rudder first differs at ms %2d -> %2d ms later\n", k, first, first - (int)k);
    }
}
