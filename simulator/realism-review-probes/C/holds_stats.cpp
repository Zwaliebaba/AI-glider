// Probe C3: the "holds" scenario of autopilot_test.cpp under different wind models, with the
// excursions written out instead of judged. Links against the PATCHED copies.
//   holds_stats name=value ...   (model, rollgust, from, sigma, convective, clength, updraught, seeds, first, wind)
// One CSV row per airframe, wind and seed.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "flight.h"

namespace {

Patch g_patch;

double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
double height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }

// Exactly as in autopilot_test.cpp.
Channels sticks_after_climb(Flight &flight) {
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

struct Range {
    double low = 1e9, high = -1e9, sum = 0, squares = 0;
    int count = 0;
    void add(double v) { low = std::min(low, v), high = std::max(high, v), sum += v, squares += v * v, ++count; }
    double mean() const { return count ? sum / count : 0; }
    double deviation() const { return count ? std::sqrt(std::max(0.0, squares / count - mean() * mean())) : 0; }
    double rms() const { return count ? std::sqrt(squares / count) : 0; }
};

struct Watch {
    Range height, speed, bank, sideslip, elevator, rudder, aileron, throttle, climb;
    double attitude_error = 0, height_error = 0, speed_error = 0, position_error = 0;
    bool flying = true;
};

Watch watch(Flight &flight, double seconds) {
    Watch w;
    for (int i = 0; i < seconds * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.advance(0.02);
        const AircraftState &s = flight.aircraft().state;
        const Estimator &e = flight.autopilot().estimator;
        w.height.add(height(flight));
        w.speed.add(flight.airspeed());
        w.bank.add(roll(flight));
        const Vec3 air = quat_unrotate(s.attitude, vec3_sub(s.velocity, flight.wind()));
        w.sideslip.add(rad_to_deg(std::asin(air.y / std::max(0.1, vec3_norm(air)))));
        w.elevator.add(rad_to_deg(flight.controls().elevator));
        w.rudder.add(rad_to_deg(flight.controls().rudder));
        w.aileron.add(rad_to_deg(flight.controls().aileron));
        w.throttle.add(flight.controls().throttle);
        w.climb.add(-s.velocity.z);
        const double tilt = std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude));
        w.attitude_error = std::max(w.attitude_error, rad_to_deg(tilt));
        w.height_error = std::max(w.height_error, std::fabs(static_cast<double>(estimator_height(&e)) - height(flight)));
        w.speed_error = std::max(w.speed_error, std::fabs(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed()));
        w.position_error = std::max(w.position_error, std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                                                static_cast<double>(e.state.position.y) - s.position.y));
    }
    w.flying = flight.phase() == Phase::Flying && flight.supervisor().mode == MODE_AUTOPILOT;
    return w;
}

int fails = 0;
int outside(double value, double low, double high) {
    const int bad = !(value >= low && value <= high);
    fails += bad;
    return bad;
}

void holds(Airframe airframe, double wind, unsigned seed) {
    Flight f(seed);
    f.patch = g_patch;
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(0.1);
    const bool engaged = f.supervisor().mode == MODE_AUTOPILOT;
    f.advance(15);
    const double target = static_cast<double>(f.autopilot().target.height);
    // The bank the autopilot took over and holds: zero only if the glider was within 10 degrees of level.
    const double level_bank_target = degrees(f.autopilot().target.bank);
    const Watch l = watch(f, 60);
    const double gust = wind;
    fails = 0;
    // The bands of autopilot_test.cpp, level flight.
    int level_bad = !engaged + !l.flying;
    level_bad += outside(l.height.low - target, -2.5 - 0.5 * gust, 2.5);
    level_bad += outside(l.height.high - target, -2.5, 2.5 + 0.5 * gust);
    level_bad += outside(l.speed.low / cruise(f), 0.85 - 0.06 * gust, 1.1);
    level_bad += outside(l.speed.high / cruise(f), 0.9, 1.15 + 0.08 * gust);
    level_bad += outside(l.bank.low, -5 - 2 * gust, 5);
    level_bad += outside(l.bank.high, -5, 5 + 2 * gust);
    level_bad += outside(l.attitude_error, 0, 4 + 0.5 * gust);
    level_bad += outside(l.speed_error, 0, 0.9 + 0.35 * gust);
    level_bad += outside(l.height_error, 0, 2.5);
    level_bad += outside(l.position_error, 0, 7);

    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    int guard = 0;
    while (f.autopilot().target.bank < radians(20) && ++guard < 500) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    const Watch t = watch(f, 60);
    const double bank = degrees(f.autopilot().target.bank);
    int circle_bad = !t.flying;
    circle_bad += outside(t.bank.low - bank, -5 - 2.5 * gust, 5);
    circle_bad += outside(t.bank.high - bank, -5, 5 + 2.5 * gust);
    circle_bad += outside(t.height.low - target, -3 - 0.5 * gust, 3);
    circle_bad += outside(t.height.high - target, -3, 3 + 0.5 * gust);
    circle_bad += outside(t.attitude_error, 0, 4 + 0.7 * gust);

    std::printf("%s,%.0f,%u,%d,%d,", airframe == Airframe::Span50 ? "50cm" : "EasyStar", wind, seed, level_bad, circle_bad);
    std::printf("%.3f,%.3f,%.3f,", l.height.low - target, l.height.high - target, l.height.deviation());
    std::printf("%.4f,%.4f,%.4f,", l.speed.low / cruise(f), l.speed.high / cruise(f), l.speed.deviation());
    std::printf("%.3f,%.3f,%.3f,", l.bank.low, l.bank.high, l.bank.deviation());
    std::printf("%.3f,%.3f,%.3f,%.3f,", l.attitude_error, l.speed_error, l.height_error, l.position_error);
    std::printf("%.3f,%.3f,%.3f,%.3f,%.4f,", l.sideslip.rms(), l.elevator.deviation(), l.rudder.deviation(), l.aileron.deviation(), l.throttle.deviation());
    std::printf("%.4f,%.4f,", l.throttle.low, l.throttle.high);
    std::printf("%.3f,%.3f,%.3f,", t.bank.low - bank, t.bank.high - bank, t.bank.deviation());
    std::printf("%.3f,%.3f,%.3f,", t.height.low - target, t.height.high - target, t.attitude_error);
    std::printf("%.4f,%.4f,%.3f,", t.speed.low / cruise(f), t.speed.high / cruise(f), t.sideslip.rms());
    // Appended in the second version of this probe; the columns before are unchanged.
    std::printf("%.3f,%.3f,%.3f\n", level_bank_target, l.bank.low - level_bank_target, l.bank.high - level_bank_target);
}

}  // namespace

int main(int count, char **arguments) {
    int seeds = 20, first = 1;
    double only_wind = -1;
    for (int i = 1; i < count; ++i) {
        double value = 0;
        char name[64];
        if (std::sscanf(arguments[i], "%63[a-z_]=%lf", name, &value) != 2) return 2;
        if (!std::strcmp(name, "model")) g_patch.wind_model = static_cast<int>(value);
        else if (!std::strcmp(name, "rollgust")) g_patch.roll_gust_on_original = value != 0;
        else if (!std::strcmp(name, "from")) g_patch.wind_from_deg = value;
        else if (!std::strcmp(name, "sigma")) g_patch.sigma_scale = value;
        else if (!std::strcmp(name, "convective")) g_patch.convective_sigma_w = value;
        else if (!std::strcmp(name, "clength")) g_patch.convective_length = value;
        else if (!std::strcmp(name, "updraught")) g_patch.steady_updraught = value;
        else if (!std::strcmp(name, "seeds")) seeds = static_cast<int>(value);
        else if (!std::strcmp(name, "first")) first = static_cast<int>(value);
        else if (!std::strcmp(name, "wind")) only_wind = value;
        else if (!std::strcmp(name, "lull")) g_patch.lull_factor = value;        // mean wind times this ...
        else if (!std::strcmp(name, "lulltime")) g_patch.lull_time = value;      // ... from this time after the throw, s
        else if (!std::strcmp(name, "lullseconds")) g_patch.lull_seconds = value;
        else if (!std::strcmp(name, "shift")) g_patch.shift_deg = value;         // the mean wind turns by this, deg ...
        else if (!std::strcmp(name, "shifttime")) g_patch.shift_time = value;
        else if (!std::strcmp(name, "shiftseconds")) g_patch.shift_seconds = value;
        else return 2;
    }
    std::printf("airframe,wind,seed,level_bad,circle_bad,"
                "l_h_low,l_h_high,l_h_sd,l_v_low,l_v_high,l_v_sd,l_bank_low,l_bank_high,l_bank_sd,"
                "l_att_err,l_v_err,l_h_err,l_pos_err,l_beta_rms,l_elev_sd,l_rud_sd,l_ail_sd,l_thr_sd,l_thr_low,l_thr_high,"
                "c_bank_low,c_bank_high,c_bank_sd,c_h_low,c_h_high,c_att_err,c_v_low,c_v_high,c_beta_rms,"
                "l_bank_target,l_dbank_low,l_dbank_high\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0, 4.0, 6.0}) {
            if (only_wind >= 0 && wind != only_wind) continue;
            for (int seed = first; seed < first + seeds; ++seed) holds(airframe, wind, static_cast<unsigned>(seed));
        }
    }
    return 0;
}
