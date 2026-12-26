// Claim 7: faults other than "silent" or "zero". Scenario of broken_sensor() in autopilot_test.cpp
// (wind 2 m/s, climb to 30 m, autopilot on, 20 s, then the fault), seeds 1..N, watched for 120 s.
#include <cstdlib>
#include <cstring>
#include <functional>
#include "v2_harness.h"
#include "hooks.h"
struct Case { const char *name; std::function<void(Hooks &)> set; Fault lib_fault; };
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    const double wind = argc > 2 ? atof(argv[2]) : 2;
    const Case cases[] = {
        {"none", [](Hooks &) {}, Fault::None},
        {"airspeed reads zero (the simulator's fault)", [](Hooks &) {}, Fault::Airspeed},
        {"airspeed: trapped pressure, noise goes on", [](Hooks &h) { h.airspeed_stuck = true; }, Fault::None},
        {"airspeed: last reading repeated exactly", [](Hooks &h) { h.airspeed_frozen = true; }, Fault::None},
        {"airspeed pressure x 1.5", [](Hooks &h) { h.airspeed_fault_gain = 1.5; }, Fault::None},
        {"airspeed pressure x 0.5", [](Hooks &h) { h.airspeed_fault_gain = 0.5; }, Fault::None},
        {"barometer silent (the simulator's fault)", [](Hooks &) {}, Fault::Barometer},
        {"barometer: trapped pressure, noise goes on", [](Hooks &h) { h.baro_stuck = true; }, Fault::None},
        {"barometer: last reading repeated exactly", [](Hooks &h) { h.baro_frozen = true; }, Fault::None},
        {"roll gyro offset +2 deg/s", [](Hooks &h) { h.gyro_step[0] = deg_to_rad(2); }, Fault::None},
        {"roll gyro offset +0.5 deg/s", [](Hooks &h) { h.gyro_step[0] = deg_to_rad(0.5); }, Fault::None},
    };
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (const Case &k : cases) {
        int noticed_sensor = 0, noticed_status = 0, slow = 0, steep = 0, ground = 0, fallback = 0;
        double worst_att = 0, height_range = 0, worst_speed_err = 0, lowest_share = 9, highest_share = 0;
        for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
            g_h = Hooks{};
            Flight f(seed); f.set_airframe(af); f.set_wind(wind);
            Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(20);
            k.set(g_h); g_h.start_ms = f.now_ms(); f.set_fault(k.lib_fault);
            const double h0 = height_h(f);
            double lo = h0, hi = h0, slowest = 9e9, fastest = 0, bank = 0, att = 0, sperr = 0; bool sensor_flag = false, status_flag = false, fb = false;
            for (int i = 0; i < 120 * 50 && f.phase() == Phase::Flying; ++i) {
                f.advance(0.02);
                const AircraftState &s = f.aircraft().state; const Estimator &e = f.autopilot().estimator;
                lo = std::min(lo, height_h(f)); hi = std::max(hi, height_h(f));
                slowest = std::min(slowest, f.airspeed()); fastest = std::max(fastest, f.airspeed());
                bank = std::max(bank, std::fabs(roll_deg(f)));
                att = std::max(att, rad_to_deg(std::hypot((double)e.roll - quat_roll(s.attitude), (double)e.pitch - quat_pitch(s.attitude))));
                sperr = std::max(sperr, std::fabs((double)estimator_airspeed_now(&e) - f.airspeed()));
                for (int q = 0; q < SENSOR_COUNT; ++q) if (e.sensor[q].failed || !estimator_sensor_ok(&e, (Sensor)q)) sensor_flag = true;
                if (f.autopilot().status != AUTOPILOT_READY) status_flag = true;
                if (f.supervisor().mode == MODE_FALLBACK) fb = true;
            }
            noticed_sensor += sensor_flag; noticed_status += status_flag; fallback += fb;
            slow += slowest < 0.8 * cruise(f); steep += bank > 45; ground += f.phase() != Phase::Flying;
            worst_att = std::max(worst_att, att); height_range = std::max(height_range, std::max(hi - h0, h0 - lo)); worst_speed_err = std::max(worst_speed_err, sperr);
            lowest_share = std::min(lowest_share, slowest / cruise(f)); highest_share = std::max(highest_share, fastest / cruise(f));
        }
        std::printf("%s %-46s: estimator flags a sensor %2d/%d, autopilot status not READY %2d, fallback %2d | below 0.8 cruise %2d, bank > 45 deg %2d, on the ground %2d | speed %.2f..%.2f of cruise, height off by up to %5.1f m, attitude error up to %4.1f deg, speed error up to %.1f m/s\n",
            af == Airframe::Span50 ? "50cm" : "ES  ", k.name, noticed_sensor, seeds, noticed_status, fallback, slow, steep, ground, lowest_share, highest_share, height_range, worst_att, worst_speed_err);
        std::fflush(stdout);
    }
}
