// Review D: radio. The simulator's link is perfect until it is switched off. The supervisor only
// reacts to 0.5 s without a frame, so lost single frames should not matter and fades should look
// like the T key. The pilot climbs by hand (the test's law) at 0.6 throttle for 60 s.
#include "harness.h"

namespace {

void fly(Airframe a, const char *name) {
    Flight flight(7);
    flight.set_airframe(a);
    flight.set_wind(2);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    g_inject.start_ms = flight.now_ms() + 5000;
    int changes = 0, to_autopilot = 0, to_fallback = 0;
    double motor_off = 0, top = 0, bank = 0;
    SupervisorMode last = flight.supervisor().mode;
    for (int i = 0; i < 60 * 50 && flight.phase() == Phase::Flying; ++i) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = 0.2;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
        const SupervisorMode mode = flight.supervisor().mode;
        if (mode != last) {
            ++changes;
            if (mode == MODE_AUTOPILOT) ++to_autopilot;
            if (mode == MODE_FALLBACK) ++to_fallback;
        }
        last = mode;
        if (i > 250 && flight.controls().throttle == 0) motor_off += 0.02;
        top = std::max(top, flight.height());
        bank = std::max(bank, std::fabs(true_roll(flight)));
    }
    std::printf("%-44s %-8s | mode changes %2d (to autopilot %d, to fallback %d) | motor off for %4.1f of 55 s | motor locked at the end %d | top %5.1f m, end %5.1f m | worst bank %4.1f deg | %s\n",
                name, name_of(a), changes, to_autopilot, to_fallback, motor_off, flight.supervisor().motor_locked, top, flight.height(), bank,
                flight.phase() == Phase::Flying ? "flying" : flight.phase() == Phase::Landed ? "landed" : "CRASHED");
}

}  // namespace

int main() {
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        g_inject = Inject{};
        fly(a, "perfect link");
        for (const double loss : {0.3, 0.6, 0.8, 0.9}) {
            g_inject = Inject{};
            g_inject.radio_loss = loss;
            char name[64];
            std::snprintf(name, sizeof name, "%.0f %% of frames lost at random", 100 * loss);
            fly(a, name);
        }
        for (const double fade : {0.4, 0.6, 1.0, 2.0}) {
            g_inject = Inject{};
            g_inject.radio_fade_period = 10, g_inject.radio_fade_length = fade;
            char name[64];
            std::snprintf(name, sizeof name, "fade of %.1f s every 10 s", fade);
            fly(a, name);
        }
    }
    g_inject = Inject{};
}
