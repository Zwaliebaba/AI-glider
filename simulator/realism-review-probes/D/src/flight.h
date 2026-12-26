// Review D: patched copy of simulator/src/flight.h. Additions are marked "review D".
// One simulated flying session: the glider, its sensors, the real software of board 1 and board 2,
// wind and the ground.
// Has no window or graphics, so the tests can fly it too.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <random>

extern "C" {
#include "sim/aircraft.h"
#include "supervisor/supervisor.h"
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
};

class Flight {
public:
    static constexpr double kLaunchHeight = 1.8;  // m, the pilot's hand

    explicit Flight(unsigned seed = 1);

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

    // review D: for the probes.
    std::uint32_t now_ms() const { return now_ms_; }
    const Controls &wanted() const { return wanted_; }
    const Sensors &sensors() const { return sensors_; }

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
    std::mt19937 random_;
    double pending_ms_ = 0;
    std::uint32_t now_ms_ = 0;
    std::uint32_t flown_ms_ = 0;

    // review D: state of the injected servo, motor and radio terms.
    Controls latched_{}, servo_{};
    std::deque<Controls> pipeline_;
    double throttle_wanted_ = 0, thrust_ = 0;
    double body_drag_area_ = 0;
    void step_hand();
    std::mt19937 extra_random_{12345};
};
