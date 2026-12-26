// Specialist F, closed-loop probe: flies the scenarios of simulator/tests/autopilot_test.cpp and
// simulator/tests/flight_test.cpp on perturbed parameter sets and on other seeds.
//
//   cl <a50|es> <samples.csv> <out.csv> <first> <last> <mode>
//
// mode  mc     rows first..last of the sample file: airframe parameters from the row, test seeds
//       world  rows first..last: repository airframe, world and sensor constants from the row
//       seeds  repository airframe and constants, seeds first..last in place of the test's seeds
//       full   row 0 only, every scenario of autopilot_test with the test's own seeds and winds
//
// Linked against flight_F.cpp, sensors_F.cpp and aircraft_F.c, the copies that are bit-identical
// to the repository at default settings (see verify_*). The scenario code below is copied from the
// tests; every band is the test's band. Differences from the tests, all marked "F:":
//   - the two unguarded while-loops have a time limit, so a glider that never gets there cannot hang;
//   - a "setup" record says whether the scripted pilot reached the starting condition at all;
//   - "info" records carry values without a verdict.
// Output, long format: label,scenario,kind,name,value,low,high,ok
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>

#include "flight.h"
#include "samples.h"

namespace {

FILE *out = nullptr;
std::string label, scenario;

void record(const char *kind, const char *what, double value, double low, double high) {
    const bool ok = value >= low && value <= high;
    std::fprintf(out, "%s,%s,%s,\"%s\",%.6g,%g,%g,%d\n", label.c_str(), scenario.c_str(), kind, what, value, low, high, ok ? 1 : 0);
}
void between(const char *what, double value, double low, double high) { record("check", what, value, low, high); }
void check(const char *what, bool ok) { between(what, ok ? 1 : 0, 1, 1); }
void setup(const char *what, bool ok) { record("setup", what, ok ? 1 : 0, 1, 1); }
void info(const char *what, double value) { record("info", what, value, -1e300, 1e300); }

const char *name_of(Airframe airframe) { return airframe == Airframe::Span50 ? "a50" : "es"; }

double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
// The flight computer counts height from the pilot's hand.
double height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }

// Throws the glider and climbs by hand to 30 m, then turns the auto switch on.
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
    // F: did the scripted pilot get there?
    setup("climb by hand reached 30 m", flight.height() >= 30 && flight.phase() == Phase::Flying);
    info("seconds to 30 m", flight.seconds_flown());
    c[YAW] = c[PITCH] = 0;
    c[THROTTLE] = -0.2;
    c[AUTOPILOT] = 1;
    return c;
}

struct Range {
    double low = 1e9, high = -1e9;
    void add(double v) { low = std::min(low, v), high = std::max(high, v); }
};

struct Watch {
    Range height, speed, bank;
    double attitude_error = 0, height_error = 0, speed_error = 0, position_error = 0;
    double throttle_sum = 0;
    int samples = 0;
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
        const double tilt = std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude));
        w.attitude_error = std::max(w.attitude_error, rad_to_deg(tilt));
        w.height_error = std::max(w.height_error, std::fabs(static_cast<double>(estimator_height(&e)) - height(flight)));
        w.speed_error = std::max(w.speed_error, std::fabs(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed()));
        w.position_error = std::max(w.position_error, std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                                                static_cast<double>(e.state.position.y) - s.position.y));
        w.throttle_sum += flight.controls().throttle;  // F: for the mean cruise throttle
        ++w.samples;
    }
    return w;
}

void holds(Airframe airframe, double wind, unsigned seed) {
    scenario = "holds_w" + std::to_string(static_cast<int>(wind));
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(0.1);
    check("autopilot flies", f.supervisor().mode == MODE_AUTOPILOT);
    f.advance(15);
    const double target = static_cast<double>(f.autopilot().target.height);
    Watch w = watch(f, 60);
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    const double gust = wind;
    between("level: lowest height, m", w.height.low - target, -2.5 - 0.5 * gust, 2.5);
    between("level: highest height, m", w.height.high - target, -2.5, 2.5 + 0.5 * gust);
    between("level: lowest speed, share of cruise", w.speed.low / cruise(f), 0.85 - 0.06 * gust, 1.1);
    between("level: highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.15 + 0.08 * gust);
    between("level: bank to the left, deg", w.bank.low, -5 - 2 * gust, 5);
    between("level: bank to the right, deg", w.bank.high, -5, 5 + 2 * gust);
    between("estimate: attitude error, deg", w.attitude_error, 0, 4 + 0.5 * gust);
    between("estimate: speed error, m/s", w.speed_error, 0, 0.9 + 0.35 * gust);
    between("estimate: height error, m", w.height_error, 0, 2.5);
    between("estimate: position error, m", w.position_error, 0, 7);
    info("level: mean throttle", w.samples ? w.throttle_sum / w.samples : -1);

    // Right stick for a moment, then a circle without hands.
    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    int guard = 0;  // F: the test loops without a limit
    while (f.autopilot().target.bank < radians(20) && guard++ < 500) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    w = watch(f, 60);
    check("circles", f.phase() == Phase::Flying);
    const double bank = degrees(f.autopilot().target.bank);
    between("circle: least bank, deg", w.bank.low - bank, -5 - 2.5 * gust, 5);
    between("circle: most bank, deg", w.bank.high - bank, -5, 5 + 2.5 * gust);
    between("circle: lowest height, m", w.height.low - target, -3 - 0.5 * gust, 3);
    between("circle: highest height, m", w.height.high - target, -3, 3 + 0.5 * gust);
    between("circle: attitude error, deg", w.attitude_error, 0, 4 + 0.7 * gust);
    info("circle: lowest speed, share of cruise", w.speed.low / cruise(f));

    // Stick back: climb.
    c[PITCH] = -0.35;
    f.set_channels(c);
    f.advance(5);
    c[PITCH] = 0;
    f.set_channels(c);
    f.advance(15);
    check("stick back climbs", height(f) > target + 2);

    // The pilot takes over at once.
    c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(0.1);
    check("pilot takes over", f.supervisor().mode == MODE_PILOT);
}

// A beginner switches it on because the glider is already in trouble.
void rescues(Airframe airframe, double yaw_stick, unsigned seed = 13) {
    scenario = yaw_stick > 0 ? "rescue_right" : "rescue_left";
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(2);
    Channels c = sticks_after_climb(f);
    c[AUTOPILOT] = -1;
    c[YAW] = c[ROLL] = yaw_stick;
    f.set_channels(c);
    int guard = 0;  // F: the test loops until 50 degrees or the ground
    while (std::fabs(roll(f)) < 50 && f.phase() == Phase::Flying && guard++ < 3000) f.advance(0.02);
    setup("half stick reached 50 deg of bank", std::fabs(roll(f)) >= 50 && f.phase() == Phase::Flying);
    info("seconds of half stick", guard * 0.02);
    const double start = f.height();
    info("height at switch-on, m", start);
    c[AUTOPILOT] = 1;
    c[YAW] = c[ROLL] = 0;
    f.set_channels(c);
    f.advance(4);
    const Watch w = watch(f, 20);
    check("takes over in a steep turn", f.supervisor().mode == MODE_AUTOPILOT && f.phase() == Phase::Flying);
    between("  largest bank after 4 s, deg", std::max(-w.bank.low, w.bank.high), 20, 40);
    between("  height lost, m", start - w.height.low, -5, 15);
}

void broken_sensor(Airframe airframe, Fault fault, bool keeps_flying, unsigned seed = 11) {
    static const char *names[] = {"none", "gnss", "airspeed", "barometer", "compass", "inertial"};
    scenario = std::string("broken_") + names[static_cast<int>(fault)];
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(2);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    f.set_fault(fault);
    const Watch w = watch(f, 60);
    if (!keeps_flying) {
        check("supervisor falls back", f.supervisor().mode == MODE_FALLBACK || f.phase() != Phase::Flying);
        check("motor off", f.controls().throttle == 0);
        return;
    }
    check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("lowest speed, share of cruise", w.speed.low / cruise(f), 0.7, 1.1);
    between("highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.35);
    between("height range, m", w.height.high - w.height.low, 0, 9);
    between("largest bank, deg", std::max(-w.bank.low, w.bank.high), 0, 15);
    between("attitude error, deg", w.attitude_error, 0, 8);
}

// Rounding errors build up slowly, so one flight must last long.
void long_flight() {
    scenario = "long_flight";
    Flight f(21);
    f.set_airframe(Airframe::EasyStar);
    f.set_wind(3);
    f.set_channels(sticks_after_climb(f));
    f.advance(10 * 60);
    const Watch w = watch(f, 60);
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("attitude error, deg", w.attitude_error, 0, 5);
    between("height range, m", w.height.high - w.height.low, 0, 8);
}

void radio_loss(Airframe airframe, unsigned seed = 5) {
    scenario = "radio_loss";
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(2);
    const Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(10);
    f.set_radio(false);
    f.advance(1);
    check("autopilot keeps control", f.supervisor().mode == MODE_AUTOPILOT);
    check("motor off", f.controls().throttle == 0);
    // F: the test advances 120 s in one call; the same steps here, with the extremes recorded.
    Range speed, bank;
    for (int i = 0; i < 6000; ++i) {
        f.advance(0.02);
        if (f.phase() == Phase::Flying) speed.add(f.airspeed()), bank.add(roll(f));
    }
    check("lands softly", f.phase() == Phase::Landed);
    info("came down within 120 s", f.phase() != Phase::Flying);
    info("touchdown sink, m/s", f.touchdown().sink);
    info("lowest speed in the circle, share of cruise", speed.low / cruise(f));
    info("largest bank in the circle, deg", std::max(-bank.low, bank.high));
    f.set_radio(true);
    f.advance(3);
    check("motor stays off on the ground", f.controls().throttle == 0);
}

void refuses(Airframe airframe) {
    scenario = "refuses";
    Flight f(3);
    f.set_airframe(airframe);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(1);
    check("aligns first", f.autopilot().status == AUTOPILOT_ALIGNING);
    f.advance(3);
    check("not in the hand", f.autopilot().status == AUTOPILOT_LANDED || f.autopilot().status == AUTOPILOT_TOO_LOW);
    c[AUTOPILOT] = 1;
    f.set_channels(c);
    f.advance(0.2);
    check("pilot keeps control", f.supervisor().mode == MODE_PILOT);
}

void two_broken_sensors(Airframe airframe, unsigned seed = 17) {
    scenario = "two_broken";
    Flight f(seed);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(5);
    f.set_fault(Fault::Airspeed);
    f.advance(5);
    check("airspeed tube recognised as failed", f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed);
    f.set_fault(Fault::Gnss);
    f.advance(5);
    check("without speed it gives up", f.supervisor().mode == MODE_FALLBACK && f.controls().throttle == 0);
    c[ROLL] = c[YAW] = 0.3;
    f.set_channels(c);
    f.advance(0.2);
    check("a stick gives the pilot control", f.supervisor().mode == MODE_PILOT);
}

void motor_failure(Airframe airframe, unsigned seed = 9) {
    scenario = "motor_failure";
    Flight f(seed);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(10);
    c[ARM] = -1;
    f.set_channels(c);
    const Watch w = watch(f, 15);
    between("glides: lowest speed, share of cruise", w.speed.low / cruise(f), 0.8, 1.1);
    f.advance(120);
    check("  and lands", f.phase() == Phase::Landed);
    info("touchdown sink, m/s", f.touchdown().sink);
}

// ---- from simulator/tests/flight_test.cpp ----------------------------------------------------

Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}

// Holds heading and climb angle, as a pilot with quick eyes would.
Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

void arm(Flight &flight) {
    flight.set_channels(neutral());
    flight.advance(0.5);
    Channels c = neutral();
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
}

// F: the test flies seed 1 in calm air only; wind and seed are arguments here.
void hands_off_throw_lands(Airframe airframe, double wind = 0, unsigned seed = 1) {
    scenario = "throw_w" + std::to_string(static_cast<int>(wind));
    Flight flight(seed);
    flight.set_airframe(airframe);
    flight.set_wind(wind);
    flight.set_channels(neutral());
    flight.advance(1);
    check("waits in the hand", flight.phase() == Phase::Ready);
    flight.launch();
    flight.advance(20);
    check("hands-off throw lands softly", flight.phase() == Phase::Landed);
    between("  distance, m", flight.touchdown().distance, 8, 30);
    info("touchdown sink, m/s", flight.touchdown().sink);
    info("seconds in the air", flight.seconds_flown());
}

void climbs_with(Airframe airframe, double wind, unsigned seed = 7) {
    scenario = "climb_w" + std::to_string(static_cast<int>(wind));
    Flight flight(seed);
    flight.set_airframe(airframe);
    flight.set_wind(wind);
    arm(flight);
    flight.launch();
    double worst_bank = 0;
    for (int i = 0; i < 20 * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.set_channels(pilot(flight, 0.6));
        flight.advance(0.02);
        worst_bank = std::max(worst_bank, std::fabs(quat_roll(flight.aircraft().state.attitude)));
    }
    between("  height after 20 s of climb, m", flight.height(), 15, 80);
    between("  worst bank, deg", rad_to_deg(worst_bank), 0, 45);
}

// Also what board 1 does as long as board 2 does not exist.
// F: the test flies seed 1 in calm air only; wind and seed are arguments here.
void radio_loss_glides_down_in_a_turn(Airframe airframe, double wind = 0, unsigned seed = 1) {
    scenario = "fallback_w" + std::to_string(static_cast<int>(wind));
    Flight flight(seed);
    flight.set_airframe(airframe);
    flight.set_wind(wind);
    arm(flight);
    flight.launch();
    while (flight.seconds_flown() < 20 && flight.phase() == Phase::Flying) {
        flight.set_channels(pilot(flight, 0.6));
        flight.advance(0.02);
    }
    const double start = flight.height();
    setup("still flying after 20 s of climb", flight.phase() == Phase::Flying);
    info("height at radio loss, m", start);
    flight.set_fault(Fault::Inertial);  // so the autopilot cannot take over
    flight.set_radio(false);
    flight.advance(1);
    check("supervisor falls back", flight.supervisor().mode == MODE_FALLBACK);
    between("motor off", flight.controls().throttle, 0, 0);
    between("rudder, deg", rad_to_deg(flight.controls().rudder), 0.9, 1.1);
    Range speed, bank;
    for (int i = 0; i < 6000; ++i) {  // F: 120 s as in the test, with the extremes recorded
        flight.advance(0.02);
        if (flight.phase() == Phase::Flying) speed.add(flight.airspeed()), bank.add(roll(flight));
    }
    check("comes down", flight.phase() != Phase::Flying);
    between("  mean sink, m/s", start / (flight.seconds_flown() - 21), 0.5, 2.0);
    check("  and survives", flight.phase() == Phase::Landed);
    info("touchdown sink, m/s", flight.touchdown().sink);
    info("highest airspeed, m/s", speed.high);
    info("largest bank, deg", std::max(-bank.low, bank.high));
    info("bank at touchdown, deg", roll(flight));
}

void apply_world(const SampleRow &row) {
    g_world.servo_lag = row.v[COL_SERVO_LAG];
    g_world.launch_speed = row.v[COL_LAUNCH_SPEED];
    g_world.gust_scale = row.v[COL_GUST_SCALE];
    g_world.gust_tau = row.v[COL_GUST_TAU];
    g_world.imu_noise_scale = row.v[COL_IMU_NOISE_SCALE];
    g_world.imu_offset_scale = row.v[COL_IMU_OFFSET_SCALE];
    g_world.gnss_delay_ms = static_cast<int>(row.v[COL_GNSS_DELAY_MS]);
    g_world.gnss_scale = row.v[COL_GNSS_SCALE];
    g_world.baro_scale = row.v[COL_BARO_SCALE];
    g_world.airspeed_scale = row.v[COL_AIRSPEED_SCALE];
    g_world.compass_scale = row.v[COL_COMPASS_SCALE];
}

}  // namespace

int main(int count, char **arguments) {
    if (count < 7) {
        std::fprintf(stderr, "usage: cl <a50|es> <samples.csv> <out.csv> <first> <last> <mc|world|seeds|full>\n");
        return 2;
    }
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    const int index = airframe == Airframe::Span50 ? 0 : 1;
    static SampleRow rows[MAX_ROWS];
    const int available = samples_read(arguments[2], rows, MAX_ROWS);
    out = std::fopen(arguments[3], "w");
    std::fprintf(out, "label,scenario,kind,name,value,low,high,ok\n");
    const int first = std::atoi(arguments[4]), last = std::atoi(arguments[5]);
    const std::string mode = arguments[6];
    (void)name_of;

    if (mode == "full") {
        label = "nominal";
        refuses(airframe);
        for (const double wind : {0.0, 2.0, 4.0}) {
            for (unsigned seed = 1; seed <= 5; ++seed) {
                holds(airframe, wind, seed);
            }
        }
        broken_sensor(airframe, Fault::Gnss, true);
        broken_sensor(airframe, Fault::Airspeed, true);
        broken_sensor(airframe, Fault::Barometer, true);
        broken_sensor(airframe, Fault::Compass, true);
        broken_sensor(airframe, Fault::Inertial, false);
        two_broken_sensors(airframe);
        rescues(airframe, 0.5);
        rescues(airframe, -0.5);
        radio_loss(airframe);
        motor_failure(airframe);
        if (airframe == Airframe::EasyStar) long_flight();
        hands_off_throw_lands(airframe);
        climbs_with(airframe, 0);
        climbs_with(airframe, 4);
        radio_loss_glides_down_in_a_turn(airframe);
    } else if (mode == "seeds") {
        for (int seed = first; seed <= last; ++seed) {
            const unsigned s = static_cast<unsigned>(seed);
            label = "seed" + std::to_string(seed);
            rescues(airframe, 0.5, s);
            rescues(airframe, -0.5, s);
            radio_loss(airframe, s);
            motor_failure(airframe, s);
            broken_sensor(airframe, Fault::Gnss, true, s);
            broken_sensor(airframe, Fault::Airspeed, true, s);
            broken_sensor(airframe, Fault::Barometer, true, s);
            broken_sensor(airframe, Fault::Compass, true, s);
            two_broken_sensors(airframe, s);
            for (const double wind : {0.0, 2.0, 4.0}) radio_loss_glides_down_in_a_turn(airframe, wind, s);
            for (const double wind : {2.0, 4.0}) hands_off_throw_lands(airframe, wind, s);
            std::fflush(out);
        }
    } else {
        for (int n = first; n <= last && n < available; ++n) {
            const SampleRow &row = rows[n];
            label = row.label;
            g_extras = model_extras_default();
            g_world = world_extras_default();
            if (mode == "mc" && n != 0) {
                g_extras = samples_extras(&row);
                g_world.use_config[index] = 1;
                g_world.config[index] = samples_config(&row);
            }
            if (mode == "world") apply_world(row);
            holds(airframe, 4, 1);
            holds(airframe, 0, 1);
            rescues(airframe, 0.5);
            rescues(airframe, -0.5);
            radio_loss(airframe);
            broken_sensor(airframe, Fault::Gnss, true);
            broken_sensor(airframe, Fault::Airspeed, true);
            if (mode == "mc") {
                motor_failure(airframe);
                hands_off_throw_lands(airframe);
                climbs_with(airframe, 0);
                for (const double wind : {0.0, 2.0, 4.0}) radio_loss_glides_down_in_a_turn(airframe, wind);
            } else {
                broken_sensor(airframe, Fault::Barometer, true);
                broken_sensor(airframe, Fault::Compass, true);
                hands_off_throw_lands(airframe);
            }
            std::fflush(out);
        }
    }
    std::fclose(out);
    return 0;
}
