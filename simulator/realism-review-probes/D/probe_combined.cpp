// Review D: everything at once. Each term at a size that an installed, calibrated set of parts
// could plausibly have (all of them guesses until stage 3 measures them), flown through the test's
// 15 "holds" flights. Then with one term removed at a time, to see which ones carry the result.
#include "harness.h"

namespace {
const double deg = SIM_PI / 180;

struct Parts {
    bool tube = true, static_port = true, gnss = true, imu = true, compass = true, servo = true, hand = true;
};

void install(const Parts &p, Airframe a) {
    const bool small = a == Airframe::Span50;
    g_inject = Inject{};
    if (p.tube) g_inject.pitot_scale = 1.05 * 1.05 - 1;            // reads 5 % of speed too high
    if (p.static_port) g_inject.baro_cp = -0.2, g_inject.baro_throttle = -10;
    if (p.gnss) g_inject.gnss_delay_ms = 170, g_inject.gnss_noise_gain = 2;
    if (p.imu) {
        g_inject.imu = true;
        g_inject.imu_arm[0] = small ? 0.05 : 0.15, g_inject.imu_arm[2] = small ? 0.01 : 0.03;
        g_inject.imu_tilt[0] = 1.5 * deg, g_inject.imu_tilt[1] = 2 * deg;
        g_inject.gyro_scale = 0.01, g_inject.accel_scale = 0.01;
        g_inject.vib_hz = 250;
        g_inject.vib_accel[0] = 6, g_inject.vib_accel[1] = g_inject.vib_accel[2] = 20;
        g_inject.vib_gyro[0] = g_inject.vib_gyro[1] = g_inject.vib_gyro[2] = 0.13;
    }
    if (p.compass) g_inject.compass_hard[0] = 0.1, g_inject.compass_hard[1] = -0.1, g_inject.compass_throttle[1] = 0.1;
    if (p.servo) {
        g_inject.servo = true;
        g_inject.pwm_period_ms = 20, g_inject.pwm_phase_ms = 4;
        g_inject.servo_dead_ms = 6;
        g_inject.servo_tau = 0.010;
        g_inject.servo_rate = 300 * deg;
        g_inject.servo_deadband = 0.2 * deg;
        g_inject.servo_backlash = 1.0 * deg;
    }
    if (p.hand) g_inject.hand_sway_rate = 1.5 * deg;
}

void run(const char *name, const Parts &p) {
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        install(p, a);
        const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
        line(name, a, w);
        std::printf("      level: roll rate sd %.1f deg/s, lowest speed %.3f, bank mean %.2f..%.2f deg | circle: bank %.1f..%.1f off target, lowest speed %.3f\n",
                    w.level_roll_rate_sd.high, w.level_speed_low.low, w.level_bank_mean.low, w.level_bank_mean.high, w.circle_bank_low.low,
                    w.circle_bank_high.high, w.circle_speed_low.low);
    }
}
}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 1;
    header();
    Parts all;
    if (part == 1) {
        run("all terms together", all);
        Parts p = all;
        p.servo = false;
        run("all but the servo chain", p);
    }
    if (part == 2) {
        Parts p = all;
        p.tube = false;
        run("all but the tube's scale", p);
        p = all;
        p.imu = false;
        run("all but the inertial terms", p);
    }
    if (part == 3) {
        Parts p = all;
        p.hand = false;
        run("all but the hand's sway", p);
        p = all;
        p.static_port = false, p.gnss = false, p.compass = false;
        run("all but static, GNSS and compass", p);
    }
    g_inject = Inject{};
}
