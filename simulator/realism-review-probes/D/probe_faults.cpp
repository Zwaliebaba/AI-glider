// Review D: the faults that changed the outcome on the test's single flight (seed 11, wind 2 m/s),
// now over 20 flights each: seeds 11-20 at 2 m/s wind, seeds 11-15 in still air and at 4 m/s.
// The flight is the test's broken_sensor: level with the autopilot, fault after 20 s, watched for
// 120 s. Bands as in that test: true speed 0.7 to 1.35 of cruise, height within 9 m, bank below
// 15 degrees, attitude estimate within 8 degrees, autopilot still flying.
#include "harness.h"

namespace {
const double deg = SIM_PI / 180;

struct Case {
    const char *name;
    std::function<void()> set;      // what is injected (from the fault's moment on)
    Fault simulator = Fault::None;  // or one of the simulator's own faults
};

void run(Airframe a, const Case &k, double seconds) {
    int flights = 0, missed = 0, on_the_ground = 0, flagged = 0, fallback = 0, below_stall = 0, steep = 0;
    Stat bank, low, high, range, tilt, when;
    const auto one = [&](unsigned seed, double wind) {
        g_inject = Inject{};
        if (k.set) k.set();
        const Fault fault = k.simulator;
        const Broken b = broken(a, seed, wind, [fault](Flight &f) {
            g_inject.start_ms = f.now_ms();
            if (fault != Fault::None) f.set_fault(fault);
        }, seconds);
        ++flights;
        if (b.missed) ++missed;
        if (!b.flying) ++on_the_ground;
        bool any = false;
        for (int s = 0; s < SENSOR_COUNT; ++s) {
            if (b.seconds_flagged[s] >= 0) {
                if (!any) when.add(b.seconds_flagged[s]);
                any = true;
            }
        }
        if (any) ++flagged;
        if (b.seconds_to_fallback >= 0) ++fallback;
        const double worst_bank = std::max(-b.watch.bank.low, b.watch.bank.high);
        if (b.watch.speed.low / b.cruise < 0.8) ++below_stall;
        if (worst_bank > 45) ++steep;
        bank.add(worst_bank), low.add(b.watch.speed.low / b.cruise), high.add(b.watch.speed.high / b.cruise);
        range.add(b.watch.height.high - b.watch.height.low), tilt.add(b.watch.tilt_error.high);
    };
    for (unsigned seed = 11; seed <= 20; ++seed) one(seed, 2);
    for (unsigned seed = 11; seed <= 15; ++seed) one(seed, 0), one(seed, 4);
    std::printf("%-34s %-8s | %2d/%2d %2d/%2d %2d/%2d | %2d/%2d (first %4.1f s) %2d/%2d | %5.2f %2d/%2d | %5.1f %2d/%2d | %5.1f %5.1f\n", k.name, name_of(a), missed,
                flights, on_the_ground, flights, fallback, flights, flagged, flights, when.count ? when.low : -1.0, flagged == flights ? 0 : flights - flagged,
                flights, low.low, below_stall, flights, bank.high, steep, flights, range.high, tilt.high);
    std::fflush(stdout);
}
}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 1;
    std::printf("20 flights per line, watched for 120 s after the fault.\n");
    std::printf("%-34s %-8s | %-5s %-5s %-5s | %-21s %-5s | %-11s | %-11s | %s\n", "fault", "airframe", "miss", "down", "fallb", "flagged by estimator", "never",
                "lowest v", "worst bank", "height range m, attitude error deg");
    std::printf("%-34s %-8s | %-5s %-5s %-5s | %-21s %-5s | %-11s | %-11s |\n", "", "", "bands", "", "", "", "", "and <0.8", "and >45 deg");
    const std::vector<Case> cases = {
        {"none", nullptr},
        {"airspeed: simulator's zero", nullptr, Fault::Airspeed},
        {"airspeed: stuck", [] { g_inject.pitot_frozen = true; }},
        {"airspeed: pressure x 1.3", [] { g_inject.pitot_fault_scale = 0.3; }},
        {"airspeed: pressure x 1.5", [] { g_inject.pitot_fault_scale = 0.5; }},
        {"airspeed: pressure x 0.5", [] { g_inject.pitot_fault_scale = -0.5; }},
        {"barometer: simulator's silent", nullptr, Fault::Barometer},
        {"barometer: stuck", [] { g_inject.baro_frozen = true; }},
        {"GNSS: simulator's silent", nullptr, Fault::Gnss},
        {"GNSS: repeats its last fix", [] { g_inject.gnss_frozen = true; }},
        {"compass: simulator's silent", nullptr, Fault::Compass},
        {"compass: stuck", [] { g_inject.compass_frozen = true; }},
        {"gyro: roll offset jumps 2 deg/s", [] { g_inject.imu = true, g_inject.gyro_step[0] = 2 * deg; }},
        {"gyro: roll offset jumps 5 deg/s", [] { g_inject.imu = true, g_inject.gyro_step[0] = 5 * deg; }},
    };
    const Airframe a = part == 1 ? Airframe::Span50 : Airframe::EasyStar;
    for (const Case &k : cases) run(a, k, 120);
    g_inject = Inject{};
}
