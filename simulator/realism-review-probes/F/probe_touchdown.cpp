// Why does a flight end as "crashed"? Replays the hands-off throw (D8) and the supervisor's fallback
// descent (D1) of flight_test in wind, and records the state in the last millisecond before the ground.
// Uses the repository library unchanged.
//   probe_touchdown <a50|es> <throw|fallback> <wind> <first seed> <last seed>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"

static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

int main(int count, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    const bool fallback = std::strcmp(arguments[2], "fallback") == 0;
    const double wind = std::atof(arguments[3]);
    int landed = 0, total = 0, by_sink = 0, by_speed = 0, by_bank = 0, by_pitch = 0, still = 0;
    std::printf("seed result seconds sink_mps airspeed_mps bank_deg pitch_deg distance_m\n");
    for (int seed = std::atoi(arguments[4]); seed <= std::atoi(arguments[5]); ++seed) {
        Flight f(static_cast<unsigned>(seed));
        f.set_airframe(airframe);
        f.set_wind(wind);
        if (fallback) {
            f.set_channels(neutral()); f.advance(0.5);
            Channels c = neutral(); c[ARM] = 1; f.set_channels(c); f.advance(0.1);
            f.launch();
            while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6)); f.advance(0.02); }
            f.set_fault(Fault::Inertial);
            f.set_radio(false);
        } else {
            f.set_channels(neutral());
            f.advance(1);
            f.launch();
        }
        double sink = 0, speed = 0, bank = 0, pitch = 0;
        for (int i = 0; i < 141000 && f.phase() == Phase::Flying; ++i) {
            const AircraftState &s = f.aircraft().state;
            sink = s.velocity.z, speed = f.airspeed(), bank = rad_to_deg(quat_roll(s.attitude)), pitch = rad_to_deg(quat_pitch(s.attitude));
            f.advance(0.001);
        }
        ++total;
        const char *result = f.phase() == Phase::Landed ? "landed" : f.phase() == Phase::Crashed ? "crashed" : "flying";
        if (f.phase() == Phase::Landed) ++landed;
        if (f.phase() == Phase::Flying) ++still;
        if (f.phase() == Phase::Crashed) {
            if (sink >= 2.0) ++by_sink;
            if (speed >= 10) ++by_speed;
            if (std::fabs(bank) >= 35) ++by_bank;
            if (pitch <= -25) ++by_pitch;
        }
        if (seed <= 8) std::printf("%d %s %.2f %.2f %.2f %.1f %.1f %.1f\n", seed, result, f.seconds_flown(), sink, speed, bank, pitch, f.touchdown().distance);
    }
    std::printf("%s %s wind %.0f: %d of %d landed softly; crashed by rule (a flight can break several): sink>=2 m/s %d, airspeed>=10 m/s %d, bank>=35 deg %d, pitch<=-25 deg %d; still flying %d\n",
                arguments[1], arguments[2], wind, landed, total, by_sink, by_speed, by_bank, by_pitch, still);
    return 0;
}
