// Probe E4: what the sensor model really delivers. Compiles the repository's unmodified
// simulator/src/sensors.cpp against stub versions of the five functions it calls, with the glider
// lying still (level, at rest), so every reading is offset plus noise.
// Build (from the repository root), once with each compiler:
//   g++     -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/sens.cpp simulator/src/sensors.cpp -lm -o $WORK/E/sens_gcc
//   clang++ -std=c++20 -O2 (same) -o $WORK/E/sens_clang
// Usage: sens first   -> the first readings for seed 2 (Flight(1) seeds its sensors with 2)
//        sens stats   -> noise statistics over 400 seeds x 660 s
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "sensors.h"

namespace {
std::vector<ImuSample> imu;
std::vector<GnssFix> gnss;
std::vector<float> baro, pitot;
std::vector<Vec3f> compass;
}  // namespace

extern "C" {
void autopilot_imu(Autopilot *, const ImuSample *sample, uint32_t) { imu.push_back(*sample); }
void estimator_gnss(Estimator *, const GnssFix *fix) { gnss.push_back(*fix); }
void estimator_barometer(Estimator *, float pressure) { baro.push_back(pressure); }
void estimator_airspeed(Estimator *, float pressure) { pitot.push_back(pressure); }
void estimator_compass(Estimator *, Vec3f field) { compass.push_back(field); }
}

static void clear() { imu.clear(), gnss.clear(), baro.clear(), pitot.clear(), compass.clear(); }

static void run(unsigned seed, double seconds, double throttle) {
    static Autopilot autopilot;
    Sensors sensors(seed);
    AircraftState s{};
    s.attitude.w = 1;
    for (std::uint32_t now = 1; now <= static_cast<std::uint32_t>(seconds * 1000); ++now) {
        sensors.step(s, vec3(0, 0, 0), vec3(0, 0, 0), throttle, now, autopilot);
    }
}

struct Stat {
    double n = 0, sum = 0, sq = 0;
    void add(double v) { ++n, sum += v, sq += v * v; }
    double mean() const { return sum / n; }
    double sd() const { return std::sqrt(sq / n - mean() * mean()); }
    double rms() const { return std::sqrt(sq / n); }
};

int main(int count, char **arguments) {
    if (count > 1 && std::strcmp(arguments[1], "first") == 0) {
        run(2, 0.3, 0);
        for (int i = 0; i < 2; ++i) {
            std::printf("imu %d  gyro %+.9f %+.9f %+.9f  accel %+.9f %+.9f %+.9f\n", i, imu[i].gyro.x, imu[i].gyro.y, imu[i].gyro.z,
                        imu[i].accel.x, imu[i].accel.y, imu[i].accel.z);
        }
        std::printf("gnss 0 north %+.6f east %+.6f height %+.6f  velocity %+.6f %+.6f %+.6f\n", gnss[0].north, gnss[0].east, gnss[0].height,
                    gnss[0].velocity.x, gnss[0].velocity.y, gnss[0].velocity.z);
        std::printf("baro 0 %.4f  pitot 0 %+.6f  compass 0 %+.6f %+.6f %+.6f\n", baro[0], pitot[0], compass[0].x, compass[0].y, compass[0].z);
        return 0;
    }

    // White noise of the inertial sensor: standard deviation within a run, mean over runs gives the offsets.
    for (const double throttle : {0.0, 1.0}) {
        Stat gyro_sd, accel_sd, gyro_off, accel_off;
        for (unsigned seed = 1; seed <= 100; ++seed) {
            clear();
            run(seed, 20, throttle);
            Stat g[3], a[3];
            for (const ImuSample &x : imu) {
                g[0].add(x.gyro.x), g[1].add(x.gyro.y), g[2].add(x.gyro.z);
                a[0].add(x.accel.x), a[1].add(x.accel.y), a[2].add(x.accel.z + SIM_GRAVITY);
            }
            for (int k = 0; k < 3; ++k) gyro_sd.add(g[k].sd()), accel_sd.add(a[k].sd()), gyro_off.add(g[k].mean()), accel_off.add(a[k].mean());
        }
        std::printf("inertial, throttle %.0f: white noise per 200 Hz sample: gyro %.4f deg/s (code: %.2f), accel %.4f m/s2 (code: %.2f); "
                    "offsets over 300 axis-seeds: gyro %.3f deg/s rms (code: 0.5), accel %.3f m/s2 rms (code: 0.15)\n",
                    throttle, rad_to_deg(gyro_sd.mean()), 0.1 + 0.6 * throttle, accel_sd.mean(), 0.05 + 0.5 * throttle,
                    rad_to_deg(gyro_off.rms()), accel_off.rms());
    }

    // Slow wander of GNSS position and of the barometer: spread over 400 seeds at fixed times after power-on,
    // and the drift between two times (what the estimator sees after it has set its zero at alignment).
    const double times[] = {3, 30, 60, 120, 180, 300, 660};
    const int T = 7, seeds = 400;
    Stat north[T], height[T], pressure[T], north_drift[T], pressure_drift[T];
    Stat gnss_white, baro_white, pitot_sd, pitot_off, compass_sd;
    for (unsigned seed = 1; seed <= seeds; ++seed) {
        clear();
        run(seed, 660, 0);
        // Half-second means remove most of the white part.
        const auto gnss_at = [&](double t, int axis) {
            double sum = 0;
            for (int i = 0; i < 5; ++i) {
                const GnssFix &fix = gnss[static_cast<std::size_t>(t * 10) - 3 - static_cast<std::size_t>(i)];  // fixes arrive 120 ms late
                sum += axis == 0 ? fix.north : fix.height;
            }
            return sum / 5;
        };
        const auto baro_at = [&](double t) {
            double sum = 0;
            for (int i = 0; i < 25; ++i) sum += baro[static_cast<std::size_t>(t * 50) - 1 - static_cast<std::size_t>(i)] - 101325.0;
            return sum / 25;
        };
        for (int k = 0; k < T; ++k) {
            north[k].add(gnss_at(times[k], 0)), height[k].add(gnss_at(times[k], 1)), pressure[k].add(baro_at(times[k]));
            north_drift[k].add(gnss_at(times[k], 0) - gnss_at(times[0], 0));
            pressure_drift[k].add(baro_at(times[k]) - baro_at(times[0]));
        }
        for (std::size_t i = 1; i < gnss.size(); ++i) gnss_white.add((gnss[i].north - gnss[i - 1].north) / std::sqrt(2.0));
        for (std::size_t i = 1; i < baro.size(); ++i) baro_white.add((baro[i] - baro[i - 1]) / std::sqrt(2.0));
        Stat p;
        for (const float v : pitot) p.add(v);
        pitot_sd.add(p.sd()), pitot_off.add(p.mean());
        Stat c;
        for (const Vec3f &v : compass) c.add(v.x);
        compass_sd.add(c.sd());
    }
    std::printf("\nwander after power-on, standard deviation over %d seeds (0.5 s means):\n", seeds);
    std::printf("   t_s   gnss north m (stationary 1.2)   gnss height m (2.5)   barometer Pa (8)   expected share sqrt(1-exp(-2t/tau)) gnss, baro   north drift since t=3 s   baro drift since t=3 s, Pa\n");
    for (int k = 0; k < T; ++k) {
        std::printf("  %5.0f   %8.3f                        %8.3f              %8.3f           %.3f, %.3f                                  %8.3f                 %8.3f\n", times[k], north[k].sd(), height[k].sd(), pressure[k].sd(),
                    std::sqrt(1 - std::exp(-2 * times[k] / 60)), std::sqrt(1 - std::exp(-2 * times[k] / 300)), north_drift[k].rms(), pressure_drift[k].rms());
    }
    std::printf("white parts: gnss position %.3f m (code 0.2, includes a little wander), barometer %.3f Pa (code 1.5), "
                "airspeed tube %.3f Pa (code 0.5), tube offset over seeds %.3f Pa rms (code 0.3), compass %.4f (code 0.01)\n",
                gnss_white.rms(), baro_white.rms(), pitot_sd.mean(), pitot_off.rms(), compass_sd.mean());
    return 0;
}
