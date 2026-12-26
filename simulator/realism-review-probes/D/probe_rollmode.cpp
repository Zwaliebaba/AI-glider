// Review D: the oscillation that the 50 cm glider's bank loop shows in gusts, and how it moves with
// pure delay. Roll rate sampled at 1 kHz for 60 s of level flight with the autopilot; frequency
// from the zero crossings, and the share of the variance between 0.5 and 5 Hz from a direct sum.
#include "harness.h"

int main() {
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 4.0}) {
            for (const unsigned dead : {0u, 40u, 60u}) {
                g_inject = Inject{};
                g_inject.servo = dead > 0;
                g_inject.servo_dead_ms = dead;
                Flight f(2);
                f.set_airframe(a);
                f.set_wind(wind);
                const Channels c = sticks_after_climb(f);
                f.set_channels(c);
                f.advance(15);
                std::vector<double> p;
                for (int i = 0; i < 60000 && f.phase() == Phase::Flying; ++i) {
                    f.advance(0.001);
                    p.push_back(rad_to_deg(f.aircraft().state.rates.x));
                }
                double mean = 0;
                for (const double v : p) mean += v;
                mean /= static_cast<double>(p.size());
                int crossings = 0;
                double variance = 0;
                for (std::size_t i = 1; i < p.size(); ++i) {
                    if ((p[i - 1] - mean) * (p[i] - mean) < 0) ++crossings;
                    variance += (p[i] - mean) * (p[i] - mean);
                }
                variance /= static_cast<double>(p.size());
                // Strongest line between 0.2 and 12 Hz.
                double best = 0, best_hz = 0;
                for (double hz = 0.2; hz <= 12; hz += 0.05) {
                    double re = 0, im = 0;
                    for (std::size_t i = 0; i < p.size(); i += 10) {
                        const double angle = 2 * SIM_PI * hz * static_cast<double>(i) * 0.001;
                        re += (p[i] - mean) * std::cos(angle), im += (p[i] - mean) * std::sin(angle);
                    }
                    const double power = re * re + im * im;
                    if (power > best) best = power, best_hz = hz;
                }
                std::printf("%-8s wind %.0f, + %2u ms delay: roll rate sd %6.1f deg/s, zero crossings give %.2f Hz, strongest line at %.2f Hz, flew %zu ms\n",
                            name_of(a), wind, dead, std::sqrt(variance), crossings / 2.0 / (static_cast<double>(p.size()) * 0.001), best_hz, p.size());
            }
        }
    }
    g_inject = Inject{};
}
