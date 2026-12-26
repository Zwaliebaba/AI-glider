// Probe C7: decisions D1 and D2, the two descents without a pilot, in wind, and how they touch down.
//   scenario fallback: radio_loss_glides_down_in_a_turn() of flight_test.cpp (1 degree of rudder, motor off)
//   scenario radio:    radio_loss() of autopilot_test.cpp (the autopilot circles at 20 degrees, motor off)
// with set_wind() and the seed varied. Links against the PATCHED copies, because only they record the
// state at the first touch; with model=0 the flight itself is the repository's (checked: the patched
// build reproduces autopilot_test -v byte for byte).
//   descent scenario name=value ...  (model, rollgust, from, seeds, thermal, radius, convective, clength, height)
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "flight.h"

namespace {

Patch g_patch;
double g_climb_to = 30;

Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}

Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

Channels sticks_after_climb(Flight &flight) {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    while (flight.height() < g_climb_to && flight.seconds_flown() < 120 && flight.phase() == Phase::Flying) {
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

void descend(const char *scenario, Airframe airframe, double wind, unsigned seed) {
    Flight f(seed);
    f.patch = g_patch;
    f.set_airframe(airframe);
    f.set_wind(wind);
    bool mode_ok = false;
    if (!std::strcmp(scenario, "fallback")) {
        f.set_channels(neutral());
        f.advance(0.5);
        Channels c = neutral();
        c[ARM] = 1;
        f.set_channels(c);
        f.advance(0.1);
        f.launch();
        while ((g_climb_to == 30 ? f.seconds_flown() < 20 : f.height() < g_climb_to) && f.seconds_flown() < 200 &&
               f.phase() == Phase::Flying) {
            f.set_channels(pilot(f, 0.6));
            f.advance(0.02);
        }
        f.set_fault(Fault::Inertial);
        f.set_radio(false);
        f.advance(1);
        mode_ok = f.supervisor().mode == MODE_FALLBACK;
    } else {
        const Channels c = sticks_after_climb(f);
        f.set_channels(c);
        f.advance(10);
        f.set_radio(false);
        f.advance(1);
        mode_ok = f.supervisor().mode == MODE_AUTOPILOT;
    }
    if (g_patch.thermal_w != 0) f.place_thermal(f.aircraft().state.position.x, f.aircraft().state.position.y);
    const double start = f.height(), start_time = f.seconds_flown();
    double worst_bank = 0, fastest = 0, slowest = 1e9, top = start, worst_sink = 0;
    while (f.seconds_flown() - start_time < 600 && f.phase() == Phase::Flying) {
        f.advance(0.02);
        if (f.phase() != Phase::Flying) break;
        const AircraftState &s = f.aircraft().state;
        worst_bank = std::max(worst_bank, std::fabs(rad_to_deg(quat_roll(s.attitude))));
        fastest = std::max(fastest, f.airspeed());
        slowest = std::min(slowest, f.airspeed());
        top = std::max(top, f.height());
        worst_sink = std::max(worst_sink, s.velocity.z);
    }
    const Touchdown &d = f.touchdown();
    const double time = f.seconds_flown() - start_time;
    const char *end = f.phase() == Phase::Landed ? "landed" : f.phase() == Phase::Crashed ? "crashed" : "flying";
    static const char *const points[] = {"none", "nose", "belly", "tail", "left tip", "right tip"};
    std::printf("%s,%s,%.0f,%u,%d,%s,%.1f,%.1f,%.1f,%.3f,%.1f,%.2f,%.2f,%.2f,%.1f,%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.1f\n", scenario,
                airframe == Airframe::Span50 ? "50cm" : "EasyStar", wind, seed, mode_ok ? 1 : 0, end, start, top, time,
                f.phase() == Phase::Flying ? (start - f.height()) / time : start / time, worst_bank, fastest, slowest, worst_sink,
                d.distance, points[d.point + 1], d.sink, d.airspeed, d.ground_speed, d.roll_deg, d.pitch_deg, d.drift_deg, d.wind_along,
                f.phase() == Phase::Flying ? f.height() : 0.0);
}

}  // namespace

int main(int count, char **arguments) {
    if (count < 2) return 2;
    int seeds = 20;
    double only_wind = -1;
    for (int i = 2; i < count; ++i) {
        double value = 0;
        char name[64];
        if (std::sscanf(arguments[i], "%63[a-z_]=%lf", name, &value) != 2) return 2;
        if (!std::strcmp(name, "model")) g_patch.wind_model = static_cast<int>(value);
        else if (!std::strcmp(name, "rollgust")) g_patch.roll_gust_on_original = value != 0;
        else if (!std::strcmp(name, "from")) g_patch.wind_from_deg = value;
        else if (!std::strcmp(name, "seeds")) seeds = static_cast<int>(value);
        else if (!std::strcmp(name, "thermal")) g_patch.thermal_w = value;
        else if (!std::strcmp(name, "radius")) g_patch.thermal_radius = value;
        else if (!std::strcmp(name, "convective")) g_patch.convective_sigma_w = value;
        else if (!std::strcmp(name, "clength")) g_patch.convective_length = value;
        else if (!std::strcmp(name, "updraught")) g_patch.steady_updraught = value;
        else if (!std::strcmp(name, "height")) g_climb_to = value;
        else if (!std::strcmp(name, "wind")) only_wind = value;
        else return 2;
    }
    std::printf("scenario,airframe,wind,seed,mode_ok,end,start_height,top,time,mean_sink,worst_bank,fastest,slowest,worst_sink,"
                "distance,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,height_at_end\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0, 4.0, 6.0}) {
            if (only_wind >= 0 && wind != only_wind) continue;
            for (int seed = 1; seed <= seeds; ++seed) descend(arguments[1], airframe, wind, static_cast<unsigned>(seed));
        }
    }
    return 0;
}
