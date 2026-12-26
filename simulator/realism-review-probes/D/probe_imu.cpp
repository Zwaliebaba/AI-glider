// Review D: inertial sensor. Part 1 and 2: error terms that are always there, through the test's
// 15 "holds" flights. Part 3: vibration as a tone. Part 4: faults and the rescue from a steep bank.
#include "harness.h"

namespace {
const double deg = SIM_PI / 180;
void run(const char *name, Airframe a) { line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5)); }
}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part >= 1 && part <= 3) header();
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        const bool small = a == Airframe::Span50;
        if (part == 1) {
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.imu_arm[0] = small ? 0.05 : 0.15, g_inject.imu_arm[2] = small ? 0.01 : 0.03;
            run(small ? "sensor 5 cm ahead, 1 cm below" : "sensor 15 cm ahead, 3 cm below", a);
            g_inject.imu_arm[0] = small ? 0.15 : 0.45;
            run("three times that arm", a);
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.imu_tilt[0] = 2 * deg;
            run("mounted 2 deg rolled", a);
            g_inject.imu_tilt[0] = 0, g_inject.imu_tilt[1] = 3 * deg;
            run("mounted 3 deg pitched", a);
            g_inject.imu_tilt[1] = 0, g_inject.imu_tilt[2] = 5 * deg;
            run("mounted 5 deg yawed", a);
        }
        if (part == 2) {
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.gyro_scale = 0.02, g_inject.accel_scale = 0.02;
            run("gyro and accel scale +2 %", a);
            g_inject.gyro_scale = -0.02, g_inject.accel_scale = 0;
            run("gyro scale -2 %", a);
            const auto from_level = [](Flight &f) { g_inject.start_ms = f.now_ms(); };
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.gyro_ramp[0] = g_inject.gyro_ramp[1] = 0.005 * deg, g_inject.gyro_ramp[2] = -0.005 * deg;
            line("gyro drifts 0.3 deg/s per minute", a, sweep(a, {0.0, 2.0, 4.0}, 5, from_level));
            g_inject.gyro_ramp[0] = g_inject.gyro_ramp[1] = 0.02 * deg, g_inject.gyro_ramp[2] = -0.02 * deg;
            line("gyro drifts 1.2 deg/s per minute", a, sweep(a, {0.0, 2.0, 4.0}, 5, from_level));
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.accel_ramp[0] = g_inject.accel_ramp[1] = 0.002, g_inject.accel_ramp[2] = -0.002;
            line("accel drifts 0.12 m/s2 per minute", a, sweep(a, {0.0, 2.0, 4.0}, 5, from_level));
            g_inject = Inject{};
            g_inject.imu_drop = 0.02;
            run("2 % of samples lost", a);
            g_inject.imu_drop = 0.10;
            run("10 % of samples lost", a);
        }
        if (part == 3) {
            // The simulator's own vibration: white, 0.5 m/s2 and 0.6 deg/s per sample at full throttle.
            for (const double amplitude : {10.0, 30.0, 60.0}) {
                g_inject = Inject{};
                g_inject.imu = true;
                g_inject.vib_hz = 250;
                g_inject.vib_accel[0] = 0.3 * amplitude, g_inject.vib_accel[1] = g_inject.vib_accel[2] = amplitude;
                g_inject.vib_gyro[0] = g_inject.vib_gyro[1] = g_inject.vib_gyro[2] = amplitude / 30 * 0.2;
                char name[64];
                std::snprintf(name, sizeof name, "tone %2.0f m/s2, %.0f deg/s at full thr.", amplitude, amplitude / 30 * 0.2 / deg);
                run(name, a);
            }
            for (const double hz : {203.0, 397.0}) {
                g_inject = Inject{};
                g_inject.imu = true;
                g_inject.vib_hz_fixed = hz;
                g_inject.vib_accel[0] = 9, g_inject.vib_accel[1] = g_inject.vib_accel[2] = 30;
                g_inject.vib_gyro[0] = g_inject.vib_gyro[1] = g_inject.vib_gyro[2] = 0.2;
                char name[64];
                std::snprintf(name, sizeof name, "tone 30 m/s2 fixed at %.0f Hz", hz);
                run(name, a);
            }
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.vib_hz = 250;
            g_inject.vib_accel[1] = g_inject.vib_accel[2] = 60;
            g_inject.accel_range = 4 * 9.81;
            run("tone 60 m/s2, sensor range 4 g", a);
            g_inject = Inject{};
            g_inject.imu = true;
            g_inject.vib_white_accel = 30, g_inject.vib_white_gyro = 0.3;
            run("white 30 m/s2, 17 deg/s per 1 kHz", a);
        }
        if (part == 4) {
            const auto start = [](Flight &f) { g_inject.start_ms = f.now_ms(); };
            if (small) broken_header();
            g_inject = Inject{};
            broken_line("simulator's fault: silent", a, broken(a, 11, 2, [](Flight &f) { f.set_fault(Fault::Inertial); }));
            g_inject.imu_frozen = true;
            broken_line("repeats its last sample", a, broken(a, 11, 2, start));
            for (const double step : {2.0, 5.0, 20.0}) {
                g_inject = Inject{};
                g_inject.imu = true;
                g_inject.gyro_step[0] = step * deg;
                char name[64];
                std::snprintf(name, sizeof name, "roll gyro jumps %.0f deg/s", step);
                broken_line(name, a, broken(a, 11, 2, start));
            }
            for (const double step : {1.0, 3.0}) {
                g_inject = Inject{};
                g_inject.imu = true;
                g_inject.accel_step[1] = step;
                char name[64];
                std::snprintf(name, sizeof name, "sideways accel jumps %.0f m/s2", step);
                broken_line(name, a, broken(a, 11, 2, start));
            }
            g_inject = Inject{};
            for (const double stick : {0.5, -0.5}) {
                g_inject = Inject{};
                rescue_line(stick > 0 ? "rescue, right (the test)" : "rescue, left (the test)", a, rescue(a, stick));
                g_inject.imu = true;
                g_inject.gyro_range = 250 * deg;
                rescue_line("  gyro range 250 deg/s", a, rescue(a, stick));
                g_inject = Inject{};
                g_inject.imu = true;
                g_inject.gyro_scale = 0.02, g_inject.imu_tilt[0] = 2 * deg, g_inject.imu_arm[0] = small ? 0.05 : 0.15;
                rescue_line("  scale 2 %, rolled 2 deg, arm", a, rescue(a, stick));
            }
            g_inject = Inject{};
        }
    }
    g_inject = Inject{};
}
