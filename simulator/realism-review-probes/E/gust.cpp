// Probe E6: statistics of the gust process of Flight::step_wind as the simulator runs it (1 ms step),
// and what the same recurrence would give at other step sizes.
// Build as the C++ probe of shared.md. The glider stays in the hand (height 1.8 m), so wind() = profile + gust.
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "flight.h"

int main() {
    const double W = 4;
    Flight f(1);
    f.set_wind(W);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    const double mean = -W * std::log(1.8 / 0.03) / std::log(10 / 0.03);
    const int n = 4000000;  // 4000 s at 1 kHz
    std::vector<float> gx(n), gy(n), gz(n);
    for (int i = 0; i < n; ++i) {
        f.advance(0.001);
        const Vec3 w = f.wind();
        gx[i] = static_cast<float>(w.x - mean), gy[i] = static_cast<float>(w.y), gz[i] = static_cast<float>(w.z);
    }
    const auto report = [&](const char *name, const std::vector<float> &g, double sigma) {
        double sum = 0, sq = 0, inc = 0;
        for (int i = 0; i < n; ++i) sum += g[i], sq += static_cast<double>(g[i]) * g[i];
        for (int i = 1; i < n; ++i) inc += static_cast<double>(g[i] - g[i - 1]) * (g[i] - g[i - 1]);
        const double m = sum / n, var = sq / n - m * m;
        std::printf("%s: mean %+.3f, sd %.3f m/s (code: %.2f), 1 ms increment rms %.5f m/s (sigma*sqrt(2 dt/tau) = %.5f), autocorrelation at", name, m,
                    std::sqrt(var), sigma, std::sqrt(inc / (n - 1)), sigma * std::sqrt(2 * 0.001 / 2));
        for (const double lag : {0.5, 1.0, 2.0, 4.0}) {
            const int k = static_cast<int>(lag * 1000);
            double acc = 0;
            for (int i = k; i < n; ++i) acc += (g[i] - m) * (g[i - k] - m);
            std::printf(" %.1f s: %.3f (exp(-lag/2 s) = %.3f)", lag, acc / (n - k) / var, std::exp(-lag / 2));
        }
        std::printf("\n");
    };
    std::printf("gusts of Flight at mean wind %.0f m/s, 4000 s at the simulator's 1 ms step, seed 1 (sd of an sd estimate here: about 3%%)\n", W);
    report("north", gx, 0.20 * W);
    report("east ", gy, 0.20 * W);
    report("down ", gz, 0.08 * W);

    // The same recurrence at other step sizes: g += -g*dt/tau + sigma*sqrt(2 dt/tau)*N.
    std::printf("\nthe same recurrence at other step sizes (sigma 0.8 m/s, tau 2 s, 20000 s each): step, sd, exact sd sigma/sqrt(1-dt/(2 tau)), autocorrelation at 2 s\n");
    for (const double dt : {0.0005, 0.001, 0.005, 0.02, 0.1, 0.5}) {
        std::mt19937 random(1);
        std::normal_distribution<double> normal;
        const double fade = dt / 2, kick = std::sqrt(2 * fade) * 0.8;
        const long steps = static_cast<long>(20000 / dt), lag = static_cast<long>(2 / dt);
        std::vector<double> g(static_cast<std::size_t>(steps));
        double x = 0, sq = 0, acc = 0;
        for (long i = 0; i < steps; ++i) {
            x += -x * fade + kick * normal(random);
            g[static_cast<std::size_t>(i)] = x;
            sq += x * x;
            if (i >= lag) acc += x * g[static_cast<std::size_t>(i - lag)];
        }
        std::printf("  dt %6.4f s: sd %.4f, exact %.4f, autocorrelation at 2 s %.3f (continuous: 0.368)\n", dt, std::sqrt(sq / static_cast<double>(steps)),
                    0.8 / std::sqrt(1 - fade / 2), acc / static_cast<double>(steps - lag) / (sq / static_cast<double>(steps)));
    }
    return 0;
}
