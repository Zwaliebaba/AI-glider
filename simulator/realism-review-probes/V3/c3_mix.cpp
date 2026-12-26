// Verifier 3, claim 3: roll stick with and without the PC program's roll-to-rudder mix, through the
// unmodified Flight (radio frames, supervisor, servo lag). Calm air.
#include <algorithm>
#include <cstdio>
#include "flight.h"
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static double bank(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
static void run(Airframe a, double roll_stick, double yaw_stick, const char *label) {
    Flight f(1);
    f.set_airframe(a);
    Channels c = neutral();
    f.set_channels(c); f.advance(0.5);
    c[ARM] = 1; f.set_channels(c); f.advance(0.1);
    f.launch();
    // climb for 20 s as flight_test's pilot does, then glide wings-level for 10 s with neutral elevator
    const double t_climb = a == Airframe::EasyStar ? 30 : 20, t_glide = a == Airframe::EasyStar ? 50 : 12;
    while (f.seconds_flown() < t_climb + t_glide && f.phase() == Phase::Flying) {
        const AircraftState &s = f.aircraft().state;
        const bool climb = f.seconds_flown() < t_climb;
        c[THROTTLE] = climb ? 0.6 : -1;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = climb ? clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5) : 0;
        f.set_channels(c); f.advance(0.02);
    }
    const double v0 = f.airspeed(), b0 = bank(f), h0 = f.height();
    c[PITCH] = 0; c[ROLL] = roll_stick; c[YAW] = yaw_stick;
    f.set_channels(c);
    double b[5] = {0};
    double peak_slip = 0;
    for (int k = 0; k < 4; ++k) {
        for (int i = 0; i < 25; ++i) {
            f.advance(0.02);
            const AircraftState &s = f.aircraft().state;
            const Vec3 air = quat_unrotate(s.attitude, s.velocity);
            peak_slip = std::max(peak_slip, std::fabs(rad_to_deg(std::asin(air.y / vec3_norm(air)))));
        }
        b[k] = bank(f);
        if (k == 1) std::printf("%-8s %-30s V0=%.2f h0=%.0f bank0=%+.2f | ail=%+.2f rud=%+.2f deg | bank after 0.5 s %+6.2f, 1.0 s %+6.2f", a == Airframe::Span50 ? "50cm" : "EasyStar", label, v0, h0, b0,
                                rad_to_deg(f.controls().aileron), rad_to_deg(f.controls().rudder), b[0] - b0, b[1] - b0);
    }
    std::printf(", 1.5 s %+6.2f, 2.0 s %+6.2f; peak sideslip %.1f deg\n", b[2] - b0, b[3] - b0, peak_slip);
}
int main() {
    for (Airframe a : {Airframe::EasyStar, Airframe::Span50}) {
        run(a, 0.35, 0.00, "roll 0.35 (real chain)");
        run(a, 0.35, 0.35, "roll 0.35 + mix (simulator)");
        run(a, 0.00, 0.35, "yaw 0.35 alone");
        run(a, 0.15, 0.00, "roll 0.15 (real chain)");
        run(a, 0.15, 0.15, "roll 0.15 + mix (simulator)");
        run(a, 1.00, 0.00, "roll 1.0 (real chain)");
        run(a, 1.00, 1.00, "roll 1.0 + mix (simulator)");
    }
}
