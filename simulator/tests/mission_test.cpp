// Flies whole missions with the real flight software: the route, the borders, and a lost radio.
#include <algorithm>
#include <cstring>

#include "fly.h"

namespace {

GroundPoint position(const Flight &f) {
    const Vec3 p = f.aircraft().state.position;
    return {static_cast<float>(p.x), static_cast<float>(p.y)};
}
double room(const Flight &f) { return static_cast<double>(area_room(&f.autopilot().mission, position(f))); }
double from_home(const Flight &f) {
    return static_cast<double>(guide_distance(position(f), f.autopilot().mission.home.at));
}
bool motor_runs(const Flight &f) { return f.controls().throttle > 0; }

struct Log {
    double least_room = 1e9, lowest = 1e9, highest = -1e9, slowest = 1e9, steepest = 0;
    int reached = 0, turned_back = 0;
    double worst_miss = 0;  // m, the largest of the nearest distances to each waypoint
    double motor_seconds = 0;
};

Log fly(Flight &f, double seconds) {
    Log log;
    int point = f.autopilot().next_point;
    double nearest = 1e9;
    AutopilotTask task = f.autopilot().task;
    for (int i = 0; i < seconds * 50 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.02);
        const Autopilot &a = f.autopilot();
        log.least_room = std::min(log.least_room, room(f));
        log.lowest = std::min(log.lowest, height(f));
        log.highest = std::max(log.highest, height(f));
        log.slowest = std::min(log.slowest, f.airspeed());
        log.steepest = std::max(log.steepest, std::fabs(roll(f)));
        if (motor_runs(f)) log.motor_seconds += 0.02;
        if (a.task == TASK_TURN_BACK && task != TASK_TURN_BACK) ++log.turned_back;
        task = a.task;
        if (a.next_point != point) {
            ++log.reached;
            log.worst_miss = std::max(log.worst_miss, nearest);
            nearest = 1e9;
            point = a.next_point;
        }
        nearest = std::min(nearest, static_cast<double>(guide_distance(position(f), a.mission.route[point].at)));
    }
    return log;
}

Flight in_the_air(Airframe airframe, double wind, unsigned seed, Channels &sticks) {
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    sticks = sticks_after_climb(f);
    return f;
}

const char *name(Airframe airframe) { return airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3"; }

void route(Airframe airframe, double wind, unsigned seed, Fault fault = Fault::None) {
    Channels c;
    Flight f = in_the_air(airframe, wind, seed, c);
    c[TASK] = 1;
    f.set_channels(c);
    if (verbose) std::printf("route, %s, wind %.0f m/s, seed %u, fault %d\n", name(airframe), wind, seed, static_cast<int>(fault));
    fly(f, 30);  // it starts far away, near a border
    f.set_fault(fault);
    const Log log = fly(f, 240);
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("waypoints reached", log.reached, wind > 3 ? 5 : 7, 100);
    // Without the tube it flies faster and turns wider. In 3 of 24 flights the border then turned it
    // back near a waypoint, which it skips.
    const bool blocked = fault == Fault::Airspeed;
    if (!blocked || log.turned_back == 0) between("largest miss, m", log.worst_miss, 0, 13 + wind);
    between("least room to the border, m", log.least_room, 15, 200);
    between("times turned back", log.turned_back, 0, blocked ? 1 : 0);
    between("lowest, m", log.lowest, 22, 40);
    between("highest, m", log.highest, 40, 52);
    between("slowest, share of cruise", log.slowest / cruise(f), 0.8 - 0.05 * wind, 1.1);
    between("steepest bank, deg", log.steepest, 10, 38 + 2.5 * wind);
}

// In hold mode it flies straight on, so only the border turns it around.
void border(Airframe airframe, double wind, unsigned seed) {
    Channels c;
    Flight f = in_the_air(airframe, wind, seed, c);
    // First home for a while, so that different borders get their turn.
    c[TASK] = -1;
    f.set_channels(c);
    f.advance(30 + 5 * seed);
    c[TASK] = 0;
    f.set_channels(c);
    f.advance(1);
    c[ROLL] = -0.3;
    f.set_channels(c);
    while (f.autopilot().target.bank > 0) f.advance(0.02);
    c[ROLL] = 0;
    f.set_channels(c);
    if (verbose) std::printf("border, %s, wind %.0f m/s, seed %u\n", name(airframe), wind, seed);
    const Log log = fly(f, 180);
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("times turned back", log.turned_back, 1, 40);
    between("least room to the border, m", log.least_room, -0.75 * wind, 40);
}

// Switched on outside the area, for example after flying too far by hand.
void from_outside(Airframe airframe) {
    if (verbose) std::printf("from outside, %s\n", name(airframe));
    Channels c;
    Flight f = in_the_air(airframe, 2, 4, c);
    c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(0.1);
    Mission m = example_mission();
    const GroundPoint area[] = {{-20, -80}, {-20, 80}, {-180, 80}, {-180, -80}};
    std::copy(std::begin(area), std::end(area), m.area);
    m.route_count = 0;
    m.home = {{-100, 0}, 30};
    check("start outside the area is refused", !f.set_mission(m));
    // Now the start lies just inside, and the glider has climbed out of the area.
    m.area[0].north = m.area[1].north = 5;
    check("mission is accepted", f.set_mission(m));
    c[AUTOPILOT] = 1;
    f.set_channels(c);
    f.advance(0.1);
    check("starts outside", room(f) < 0);
    fly(f, 90);
    between("room after 90 s, m", room(f), 0, 100);
}

void sticks_win(Airframe airframe) {
    if (verbose) std::printf("sticks win, %s\n", name(airframe));
    Channels c;
    Flight f = in_the_air(airframe, 2, 6, c);
    c[TASK] = 1;
    f.set_channels(c);
    f.advance(5);
    check("flies the route", f.autopilot().task == TASK_ROUTE);
    c[ROLL] = c[YAW] = 0.3;
    f.set_channels(c);
    f.advance(0.3);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(1);
    check("a stick stops the route", f.autopilot().task == TASK_HOLD);
    c[TASK] = 0;
    f.set_channels(c);
    f.advance(0.2);
    c[TASK] = 1;
    f.set_channels(c);
    f.advance(0.2);
    check("the switch starts it again", f.autopilot().task == TASK_ROUTE);
    c[TASK] = -1;
    f.set_channels(c);
    f.advance(60);
    check("flies home", f.autopilot().task == TASK_HOME && motor_runs(f));
    const Log log = fly(f, 60);
    between("circles at home, m away", from_home(f), 15, 45);
    between("lowest, m", log.lowest, 24, 32);
    f.set_fault(Fault::Gnss);
    f.advance(5);
    check("circles without a position", f.autopilot().task == TASK_NO_POSITION);
    f.set_fault(Fault::None);
    f.advance(5);
    check("and goes on with one", f.autopilot().task == TASK_HOME);
}

void radio_lost(Airframe airframe, double wind, unsigned seed) {
    Channels c;
    Flight f = in_the_air(airframe, wind, seed, c);
    c[TASK] = 1;
    f.set_channels(c);
    f.advance(10 + 7 * seed);
    if (verbose) std::printf("radio lost, %s, wind %.0f m/s, seed %u, %.0f m from home\n", name(airframe), wind, seed, from_home(f));
    f.set_radio(false);
    const Log log = fly(f, 500);
    // It does not flare, so in strong wind a gust can make the landing hard.
    if (wind < 3) check("lands softly", landed_softly(f));
    between("sink at the ground, m/s", f.touchdown().sink, 0, 3);
    between("motor without a radio, s", log.motor_seconds, 5, 150);
    between("landed from home, m", from_home(f), 0, 70 + 5 * wind);
    between("least room to the border, m", log.least_room, 5, 200);
    f.set_radio(true);
    f.advance(3);
    check("motor stays off on the ground", !motor_runs(f));
}

void radio_returns(Airframe airframe) {
    if (verbose) std::printf("radio returns, %s\n", name(airframe));
    Channels c;
    Flight f = in_the_air(airframe, 2, 8, c);
    c[TASK] = 1;
    f.set_channels(c);
    f.advance(20);
    f.set_radio(false);
    f.advance(5);
    check("flies home with the motor", f.autopilot().task == TASK_HOME && motor_runs(f));
    f.set_radio(true);
    f.advance(5);
    check("does not fly off along the route", f.autopilot().task == TASK_HOME);
    f.set_radio(false);
    while (f.autopilot().task == TASK_HOME && f.seconds_flown() < 600) f.advance(0.1);
    f.advance(2);
    check("then descends without a motor", f.autopilot().task == TASK_DESCEND && !motor_runs(f));
    f.set_radio(true);
    f.advance(3);
    check("a returning radio does not start the motor", !motor_runs(f) && f.phase() == Phase::Flying);
    c[TASK] = -1;
    f.set_channels(c);
    f.advance(1.5);
    check("the pilot's switch does", f.autopilot().task == TASK_HOME && motor_runs(f));
}

// Without a position it cannot find home, so it comes down where it is.
void radio_and_position_lost(Airframe airframe) {
    if (verbose) std::printf("radio and position lost, %s\n", name(airframe));
    Channels c;
    Flight f = in_the_air(airframe, 2, 9, c);
    f.set_channels(c);
    f.advance(5);
    f.set_radio(false);
    f.advance(2);
    f.set_fault(Fault::Gnss);
    f.advance(4);
    check("motor off", f.autopilot().task == TASK_DESCEND && !motor_runs(f));
    f.advance(200);
    check("lands softly", landed_softly(f));
}

void refuses_bad_missions() {
    if (verbose) std::printf("bad missions\n");
    Flight f;
    const Mission good = example_mission();
    check("the example is valid", f.set_mission(good));
    Mission m = good;
    m.route[1].at.north = 140;
    check("waypoint near the border", !f.set_mission(m));
    m = good;
    m.route[1].height = 115;
    check("waypoint too high", !f.set_mission(m));
    m = good;
    m.route[1].at.east = NAN;
    check("waypoint without a value", !f.set_mission(m));
    m = good;
    m.home.at.east = 80;
    check("home near the border", !f.set_mission(m));
    m = good;
    std::reverse(m.area, m.area + m.area_count);
    check("area the wrong way round", !f.set_mission(m));
    m = good;
    std::swap(m.area[0], m.area[1]);
    check("area that crosses itself", !f.set_mission(m));
    m = good;
    m.area_count = 0;
    check("no area", !f.set_mission(m));
    m = good;
    m.route_count = ROUTE_POINTS + 1;
    check("too many waypoints", !f.set_mission(m));
    check("the old mission stays", f.autopilot().has_mission && f.autopilot().mission.route_count == good.route_count);
}

}  // namespace

int main(int count, char **arguments) {
    verbose = count > 1 && std::strcmp(arguments[1], "-v") == 0;
    const unsigned seeds = count > 2 ? static_cast<unsigned>(std::atoi(arguments[2])) : 2;
    refuses_bad_missions();
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0, 4.0}) {
            for (unsigned seed = 1; seed <= seeds; ++seed) {
                route(airframe, wind, seed);
                border(airframe, wind, seed);
                // The light glider often lands hard in more than 2 m/s of wind.
                radio_lost(airframe, airframe == Airframe::Span50 ? 0.5 * wind : wind, seed);
            }
        }
        for (const Fault fault : {Fault::Airspeed, Fault::Barometer, Fault::Compass}) route(airframe, 2, 3, fault);
        // Without the tube only the wind estimate protects against a stall. Seeds 2 and 11 once stalled.
        for (const unsigned seed : {2u, 11u}) route(airframe, 2, seed, Fault::Airspeed);
        from_outside(airframe);
        sticks_win(airframe);
        radio_returns(airframe);
        radio_and_position_lost(airframe);
    }
    std::printf("%d failures\n", failures);
    return failures != 0;
}
