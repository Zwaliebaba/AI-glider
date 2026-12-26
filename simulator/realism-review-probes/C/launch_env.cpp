// Probe C5: what the fixed throw hides. Varies the throw (speed, pitch, bank, whether the speed is
// through the air or over the ground) and the wind, and reports what the glider then does.
// Links against the PATCHED copies; with the default Patch the throw is the repository's.
//   launch_env sweep   (speed | pitch | roll | wind | grid | gust)
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "flight.h"

namespace {

struct Throw {
    Airframe airframe = Airframe::Span50;
    double wind = 0;
    unsigned seed = 1;
    double speed = 7.5, pitch = 3, roll = 0, yaw = 0, pitch_rate = 0, roll_rate = 0;
    bool over_ground = false;
    int mode = 0;  // 0 hands off, motor off (flight_test: hands_off_throw_lands); 1 hands off, 60 % motor;
                   // 2 the test's pilot with 60 % motor (flight_test: climbs_with)
};

Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}

void fly(const Throw &t, const char *label) {
    Flight f(t.seed);
    f.patch.launch_speed = t.speed;
    f.patch.launch_pitch_deg = t.pitch;
    f.patch.launch_roll_deg = t.roll;
    f.patch.launch_yaw_deg = t.yaw;
    f.patch.launch_pitch_rate_deg = t.pitch_rate;
    f.patch.launch_roll_rate_deg = t.roll_rate;
    f.patch.launch_speed_over_ground = t.over_ground;
    f.set_airframe(t.airframe);
    f.set_wind(t.wind);
    Channels c = neutral();
    f.set_channels(c);
    f.advance(0.5);
    if (t.mode != 0) {
        c[ARM] = 1;
        f.set_channels(c);
        f.advance(0.1);
        c[THROTTLE] = 0.6;
        f.set_channels(c);
    }
    f.advance(1.0);
    f.launch();
    double top = 0, lowest_5s = 1e9, slowest = 1e9, worst_bank = 0, worst_pitch = -1e9, lowest_pitch = 1e9, release_speed = 0;
    double height_3s = 0, height_20s = 0;
    while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) {
        if (t.mode == 2) {
            const AircraftState &s = f.aircraft().state;
            c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
            c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
            f.set_channels(c);
        }
        f.advance(0.02);
        if (f.phase() != Phase::Flying) break;
        const AircraftState &s = f.aircraft().state;
        const double time = f.seconds_flown();
        if (time < 0.3) continue;
        if (time < 0.33) release_speed = f.airspeed();
        top = std::max(top, f.height());
        if (time < 5) lowest_5s = std::min(lowest_5s, f.height());
        slowest = std::min(slowest, f.airspeed());
        worst_bank = std::max(worst_bank, std::fabs(rad_to_deg(quat_roll(s.attitude))));
        worst_pitch = std::max(worst_pitch, rad_to_deg(quat_pitch(s.attitude)));
        lowest_pitch = std::min(lowest_pitch, rad_to_deg(quat_pitch(s.attitude)));
        if (time <= 3.0) height_3s = f.height();
        height_20s = f.height();
    }
    const Touchdown &d = f.touchdown();
    const char *end = f.phase() == Phase::Landed ? "landed" : f.phase() == Phase::Crashed ? "CRASHED" : "flying";
    std::printf("%s,%s,%.0f,%u,%d,%.1f,%.0f,%.0f,%d,%.1f,%s,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%d,%.1f\n",
                label, t.airframe == Airframe::Span50 ? "50cm" : "EasyStar", t.wind, t.seed, t.mode, t.speed, t.pitch, t.roll,
                t.over_ground ? 1 : 0, t.pitch_rate, end, f.seconds_flown(), d.distance, release_speed, slowest, top, lowest_5s, worst_bank,
                worst_pitch, lowest_pitch, f.phase() == Phase::Flying ? 0 : d.sink, f.phase() == Phase::Flying ? 0 : d.ground_speed,
                d.roll_deg, d.pitch_deg, d.point, f.phase() == Phase::Flying ? height_20s : height_3s);
}

}  // namespace

int main(int count, char **arguments) {
    const char *sweep = count > 1 ? arguments[1] : "speed";
    std::printf("sweep,airframe,wind,seed,mode,speed,pitch,roll,over_ground,pitch_rate,end,time,distance,release_airspeed,"
                "slowest,top,lowest_5s,worst_bank,highest_pitch,lowest_pitch,touch_sink,touch_ground_speed,touch_roll,touch_pitch,"
                "touch_point,height_3s_or_20s\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        Throw t;
        t.airframe = airframe;
        if (!std::strcmp(sweep, "speed")) {
            for (const int mode : {0, 2}) {
                for (const double speed : {3.0, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 9.0, 10.0, 12.0}) {
                    t.mode = mode, t.speed = speed;
                    fly(t, "speed");
                }
            }
        } else if (!std::strcmp(sweep, "pitch")) {
            for (const int mode : {0, 2}) {
                for (const double pitch : {-20.0, -10.0, -5.0, 0.0, 3.0, 10.0, 20.0, 30.0, 45.0}) {
                    t.mode = mode, t.pitch = pitch;
                    fly(t, "pitch");
                }
            }
        } else if (!std::strcmp(sweep, "roll")) {
            for (const int mode : {0, 1, 2}) {
                for (const double roll : {0.0, 5.0, 10.0, 20.0, 30.0, 45.0}) {
                    t.mode = mode, t.roll = roll;
                    fly(t, "roll");
                }
            }
        } else if (!std::strcmp(sweep, "wind")) {
            // The repository throws at 7.5 m/s through the air whatever the wind; a hand throws over the ground.
            for (const int over_ground : {0, 1}) {
                for (const double wind : {0.0, 2.0, 4.0, 6.0}) {
                    for (unsigned seed = 1; seed <= 5; ++seed) {
                        t.mode = 0, t.wind = wind, t.seed = seed, t.over_ground = over_ground != 0;
                        fly(t, "wind");
                    }
                }
            }
        } else if (!std::strcmp(sweep, "grid")) {
            // A beginner's throws: speed and pitch together, motor off and hands off.
            for (const double speed : {5.0, 6.0, 7.0, 7.5, 8.0, 9.0}) {
                for (const double pitch : {-10.0, 0.0, 3.0, 10.0, 20.0, 30.0}) {
                    t.mode = 0, t.speed = speed, t.pitch = pitch;
                    fly(t, "grid");
                }
            }
        } else if (!std::strcmp(sweep, "tiny")) {
            // How much asymmetry does the calm hands-off throw survive? The model is exactly symmetric.
            for (const double roll : {0.0, 0.1, 0.5, 1.0, 2.0, 3.0, 5.0, 7.0, 10.0}) {
                t.mode = 0, t.roll = roll;
                fly(t, "tiny_roll");
            }
            t.roll = 0;
            for (const double yaw : {1.0, 2.0, 5.0, 10.0}) {
                t.mode = 0, t.yaw = yaw, t.over_ground = false;
                fly(t, "tiny_yaw");
            }
            t.yaw = 0;
        } else if (!std::strcmp(sweep, "trimspeed")) {
            // Thrown at about the trim speed instead of 7.5 m/s, in wind, hands off, motor off.
            for (const double speed : {airframe == Airframe::Span50 ? 6.0 : 8.0, 7.5}) {
                for (const double wind : {0.0, 1.0, 2.0, 3.0, 4.0}) {
                    for (unsigned seed = 1; seed <= 30; ++seed) {
                        t.mode = 0, t.speed = speed, t.wind = wind, t.seed = seed;
                        fly(t, "trimspeed");
                    }
                }
            }
        } else if (!std::strcmp(sweep, "downwind")) {
            // Thrown with the wind from behind: the hand gives 7.5 m/s over the ground.
            for (const double wind : {0.0, 2.0, 4.0}) {
                for (const int mode : {0, 2}) {
                    t.mode = mode, t.wind = wind, t.yaw = 180, t.over_ground = true;
                    fly(t, "downwind");
                }
            }
        }
    }
    return 0;
}
