// One simulated flying session: the glider, its sensors, the real software of board 1 and board 2,
// wind and the ground.
// Has no window or graphics, so the tests can fly it too.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <random>

extern "C" {
#include "sim/aircraft.h"
#include "supervisor/supervisor.h"
#include "wind_field.h"  // PATCH C
}

#include "sensors.h"

// Transmitter channels from -1 to 1, in the order the supervisor expects.
enum Channel { ROLL, PITCH, THROTTLE, YAW, ARM, AUTOPILOT, CHANNEL_COUNT = 8 };
using Channels = std::array<double, CHANNEL_COUNT>;

enum class Phase { Ready, Flying, Landed, Crashed };

// The 50 cm glider that stands in for the Ranger 600, or the EasyStar 3 that carries the first
// boards.
enum class Airframe { Span50, EasyStar };

struct Touchdown {
    double sink = 0;      // m/s
    double distance = 0;  // m from the pilot
    // PATCH C: the state at the first touch, before the simulator zeroes it.
    int point = -1;       // 0 nose, 1 belly, 2 tail, 3 left tip, 4 right tip
    double airspeed = 0, ground_speed = 0, roll_deg = 0, pitch_deg = 0;
    double drift_deg = 0;     // angle between the ground track and the nose
    double wind_along = 0;    // m/s, tailwind component along the ground track
};

// PATCH C: everything the review probes vary. The defaults reproduce the repository.
struct Patch {
    // 0 the repository's model.
    // 1 Dryden u, v, w of MIL-F-8785C below 1000 ft, uniform over the aircraft.
    // 2 as 1, and the tail meets the gust l_t/V later than the wing (pitch and yaw gust).
    // 3 as 2, and a roll gust p_g in the MIL-F-8785C form.
    // 4 as 2, and a roll gust p_g in the form JSBSim takes from Yeager (1998).
    int wind_model = 0;
    bool roll_gust_on_original = false;  // model 0 plus the roll gust of model 3
    double wind_from_deg = 0;            // direction the wind comes from; the repository: 0, north
    double sigma_scale = 1;              // on the Dryden intensities
    double convective_sigma_w = 0;       // m/s, vertical gust that does not depend on the wind
    double convective_length = 100;      // m
    double thermal_w = 0;                // m/s, core updraught of one thermal; 0: none
    double thermal_radius = 30;          // m, Gaussian radius
    double thermal_x = 0, thermal_y = 0; // m, centre at the moment set_thermal_here() is called
    bool thermal_drifts = true;          // moves with the mean wind at the glider's height
    double launch_speed = 7.5;           // m/s
    bool launch_speed_over_ground = false;  // the hand moves over the ground, not through the air
    double launch_pitch_deg = 3, launch_roll_deg = 0, launch_yaw_deg = 0;
    double launch_pitch_rate_deg = 0, launch_roll_rate_deg = 0;  // at release
    double steady_updraught = 0;         // m/s, uniform rising air
    double tail_to_wind_until = -1;      // s since the start: until then the glider is held tail to the wind,
                                         // then the pilot turns it into the wind (here the wind turns instead)
    double shift_deg = 0, shift_time = 1e9, shift_seconds = 5;   // the mean wind turns at that time
    double lull_factor = 1, lull_time = 1e9, lull_seconds = 5;   // the mean wind changes strength
};

class Flight {
public:
    static constexpr double kLaunchHeight = 1.8;  // m, the pilot's hand

    explicit Flight(unsigned seed = 1);

    Patch patch;  // PATCH C: set before reset() or set_airframe()
    Vec3 gust() const { return gust_; }                  // PATCH C: turbulence part of the wind
    Vec3 gust_rates() const { return gust_rates_; }      // PATCH C
    Vec3 mean_wind_vector(double height) const;          // PATCH C
    void place_thermal(double x, double y) { patch.thermal_x = x, patch.thermal_y = y; }
    double thermal_up() const;                           // PATCH C: updraught at the glider, m/s
    double dryden_sigma_u = 0, dryden_sigma_w = 0, dryden_Lu = 0, dryden_Lw = 0, dryden_V = 0;

    void set_channels(const Channels &channels) { channels_ = channels; }
    void set_radio(bool on) { radio_on_ = on; }
    void set_wind(double speed_at_10m) { mean_wind_ = speed_at_10m; }  // from the north

    void set_fault(Fault fault) { sensors_.set_fault(fault); }

    void set_airframe(Airframe airframe);  // also takes the glider back into the hand

    void launch();  // throws the glider into the wind
    void reset();   // back into the pilot's hand
    void advance(double seconds);

    Airframe airframe() const { return airframe_; }
    Phase phase() const { return phase_; }
    bool radio() const { return radio_on_; }
    double mean_wind() const { return mean_wind_; }
    double airspeed() const;
    double height() const { return -aircraft_.state.position.z; }
    double seconds_flown() const { return flown_ms_ / 1000.0; }
    double battery_left() const;  // 0..1
    const Aircraft &aircraft() const { return aircraft_; }
    const Controls &controls() const { return controls_; }
    const Supervisor &supervisor() const { return supervisor_; }
    const SupervisorOutput &output() const { return output_; }
    const Autopilot &autopilot() const { return autopilot_; }
    Fault fault() const { return sensors_.fault(); }
    Vec3 wind() const;
    const Touchdown &touchdown() const { return touchdown_; }

private:
    void step_supervisor();
    void step_autopilot_link();
    void step_servos();
    void step_throw();
    void step_wind();
    void check_ground();

    Aircraft aircraft_{};
    Supervisor supervisor_{};
    SupervisorOutput output_{};
    CrsfParser autopilot_parser_{};
    Autopilot autopilot_{};
    Sensors sensors_;
    Vec3 throw_velocity_{0, 0, 0};  // when it leaves the hand
    Controls wanted_{}, controls_{};  // what the servos are told, and where they are
    Channels channels_{};
    Touchdown touchdown_{};
    Airframe airframe_ = Airframe::Span50;
    Phase phase_ = Phase::Ready;
    bool radio_on_ = true;
    double mean_wind_ = 0;
    Vec3 gust_{0, 0, 0};
    // PATCH C: state of the Dryden filters (unit variance) and the gust history for the tail.
    void step_wind_dryden();
    WindField field() const;
    double mean_factor() const;
    double mean_direction() const;
    double n_u_ = 0, n_v1_ = 0, n_v2_ = 0, n_w1_ = 0, n_w2_ = 0, n_p_ = 0, n_c_ = 0;
    bool dryden_started_ = false;
    Vec3 gust_rates_{0, 0, 0};
    static constexpr int kHistory = 1024;
    std::array<Vec3, kHistory> history_{};
    int history_at_ = 0;
    std::mt19937 random_;
    std::mt19937 random2_;   // PATCH C: for the processes the repository does not have
    double extra_down_ = 0;  // PATCH C: convective vertical gust, m/s, positive down
    double pending_ms_ = 0;
    std::uint32_t now_ms_ = 0;
    std::uint32_t flown_ms_ = 0;
};
