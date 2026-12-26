// Probe E8: how much extra pure delay between the autopilot and the servos the tuned loops tolerate.
// Uses the instrumented copy x/flight.cpp (Flight::x_link_delay_ms delays the autopilot's frames).
// For each delay: autopilot engaged in level flight, 15 s to settle, then 60 s of statistics,
// seeds 1..5 (the seeds of autopilot_test), wind as given. Build: see run_x.sh.
//   delay <wind m/s>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "flight.h"

namespace {
Channels sticks_after_climb(Flight &flight) {  // copied from simulator/tests/autopilot_test.cpp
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
}  // namespace

int main(int count, char **arguments) {
    const double wind = count > 1 ? std::atof(arguments[1]) : 4;
    // delay <wind> board: the known timing of the real boards instead of the sweep: servo pulses change only
    // every 20 ms, last 2 ms, and the frame needs 3 ms for the wire and the supervisor's own 5 ms period.
    const bool board = count > 2;
    if (board) Flight::x_pwm_period_ms = 20, Flight::x_delay_ms = 2;
    const std::vector<int> delays = board ? std::vector<int>{3, 13, 23} : std::vector<int>{0, 5, 10, 15, 20, 30, 40, 50, 60, 80, 100, 120, 160, 200, 300};
    if (board) std::printf("real-board timing: pulses latched every 20 ms + 2 ms pulse; the delay column is wire + supervisor phase (3) plus 0, 10 or 20 ms for a servo's dead time\n");
    std::printf("wind %.0f m/s, seeds 1..5, 60 s of level flight on the autopilot; extra delay on the autopilot's frames\n", wind);
    std::printf("airframe  delay_ms  bank_rms_deg  bank_max_deg  rollrate_rms_deg_s  rudder_rms_deg  roll-rate zero crossings per s (x0.5 = Hz)  flights lost\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const int delay : delays) {
            Flight::x_link_delay_ms = delay;
            double bank2 = 0, rate2 = 0, rudder2 = 0, worst = 0, n = 0, crossings = 0;
            int lost = 0;
            for (unsigned seed = 1; seed <= 5; ++seed) {
                Flight f(seed);
                f.set_airframe(airframe);
                f.set_wind(wind);
                const Channels c = sticks_after_climb(f);
                f.set_channels(c);
                f.advance(15);
                double last = 0;
                for (int i = 0; i < 60 * 200 && f.phase() == Phase::Flying; ++i) {
                    f.advance(0.005);
                    const AircraftState &s = f.aircraft().state;
                    const double bank = rad_to_deg(quat_roll(s.attitude)), p = rad_to_deg(s.rates.x);
                    bank2 += bank * bank, rate2 += p * p, rudder2 += rad_to_deg(f.controls().rudder) * rad_to_deg(f.controls().rudder), ++n;
                    worst = std::fmax(worst, std::fabs(bank));
                    if (i > 0 && (p > 0) != (last > 0)) ++crossings;
                    last = p;
                }
                if (f.phase() != Phase::Flying || f.supervisor().mode != MODE_AUTOPILOT || worst > 60) ++lost;
            }
            std::printf("%-8s  %6d   %9.2f    %9.1f    %12.1f      %9.2f       %8.2f                                  %d of 5\n",
                        airframe == Airframe::Span50 ? "50cm" : "EasyStar", delay, std::sqrt(bank2 / n), worst, std::sqrt(rate2 / n),
                        std::sqrt(rudder2 / n), crossings / (n * 0.005), lost);
        }
    }
    return 0;
}
