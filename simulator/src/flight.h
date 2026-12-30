// One simulated flying session: the glider, its sensors, the real software of board 1 and board 2,
// wind and the ground.
// Has no window or graphics, so the tests can fly it too.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

extern "C"
{
#include "sim/aircraft.h"
#include "supervisor/supervisor.h"
#include "supervisor/telemetry.h"
}

#include "camera.h"
#include "pilot_screen.h"
#include "sensors.h"

// Transmitter channels from -1 to 1, in the order the supervisor expects.
enum Channel
{
  ROLL,
  PITCH,
  THROTTLE,
  YAW,
  ARM,
  AUTOPILOT,
  TASK,
  CHANNEL_COUNT = 8
};
using Channels = std::array<double, CHANNEL_COUNT>;

enum class Phase
{
  Ready,
  Flying,
  Landed,
  Crashed
};

// The 50 cm glider that stands in for the Ranger 600 and is drawn as one, or the EasyStar 3 that
// carries the first boards.
enum class Airframe
{
  Span50,
  EasyStar
};

// A route of four waypoints inside an area of 260 by 240 m, all in sight of the pilot.
Mission example_mission();

// The same area, but the route goes low between the trees. Home stays high.
Mission low_mission();

// How the glider came down. A rough landing may leave a dent, a crash means repairs.
struct Touchdown
{
  double sink = 0;         // m/s
  double ground_speed = 0; // m/s
  double distance = 0;     // m from the pilot
  bool wing_tip_first = false;
  bool hard = false; // sank too fast for a clean landing
  bool fast = false;
  bool in_the_air = false; // hit an obstacle, not the ground
  bool rough() const
  {
    return wing_tip_first || hard || fast;
  }
};

class Flight
{
public:
  static constexpr double kLaunchHeight = 1.8; // m, the pilot's hand
  static constexpr double kMotorDip = 0.15;    // V at full throttle, about 5 A through 30 milliohm

  explicit Flight(unsigned seed = 1);

  void set_channels(const Channels& channels)
  {
    channels_ = channels;
  }
  void set_radio(bool on)
  {
    radio_on_ = on;
  }
  void set_wind(double speed_at_10m)
  {
    mean_wind_ = speed_at_10m;
  } // from the north

  // The worst case: the air rises everywhere, fully from 20 m up. Real thermals are smaller.
  // Starts within seconds, as when the glider flies into one.
  void set_rising_air(double speed)
  {
    wanted_rising_air_ = speed;
  }

  // Turns the pilot with the glider in the hand. 0 is north, into the wind; 180 is downwind.
  void set_launch_heading(double degrees)
  {
    wanted_heading_ = degrees;
  }

  // A glider that is not built quite straight. Stays until it is changed.
  void set_crooked(double wing_twist_degrees, double fin_degrees);

  // What the supervisor does with a servo when nobody flies.
  void set_fallback(int servo, std::uint16_t us)
  {
    supervisor_.config.fallbackUs[servo] = us;
  }

  void set_fault(Fault fault)
  {
    sensors_.set_fault(fault);
  }

  // What stands in the field. The glider can hit it, and sees it with its camera.
  void set_obstacles(std::vector<Obstacle> obstacles)
  {
    obstacles_ = std::move(obstacles);
  }
  const std::vector<Obstacle>& obstacles() const
  {
    return obstacles_;
  }

  // Without a camera the autopilot does not know about obstacles.
  void set_camera(bool on)
  {
    camera_on_ = on;
  }
  ForwardCamera& camera()
  {
    return camera_;
  }
  const ForwardCamera& camera() const
  {
    return camera_;
  }

  // The software keeps this over a reset, as if it were stored on board. Returns whether it is valid.
  bool set_mission(const Mission& mission);
  void remove_mission(); // also takes the glider back into the hand

  void set_airframe(Airframe airframe); // also takes the glider back into the hand

  void launch(); // throws the glider into the wind
  void reset();  // back into the pilot's hand, with working sensors and the motor not armed
  void advance(double seconds);

  Airframe airframe() const
  {
    return airframe_;
  }
  Phase phase() const
  {
    return phase_;
  }
  bool radio() const
  {
    return radio_on_;
  }
  double mean_wind() const
  {
    return mean_wind_;
  }
  double rising_air() const
  {
    return wanted_rising_air_;
  }
  double launch_heading() const
  {
    return wanted_heading_;
  }
  double airspeed() const;
  double height() const
  {
    return -aircraft_.state.position.z;
  }
  std::uint32_t now_ms() const
  {
    return now_ms_;
  }
  double seconds_flown() const
  {
    return flown_ms_ / 1000.0;
  }
  double battery_left() const; // 0..1
  double cell_voltage() const; // V, of one cell, which dips while the motor pulls
  // Starts with a used battery, and with one that dips further because it is cold. Call after reset().
  void set_battery(double left, double motor_dip = kMotorDip);
  const Aircraft& aircraft() const
  {
    return aircraft_;
  }
  const Controls& controls() const
  {
    return controls_;
  }
  const Supervisor& supervisor() const
  {
    return supervisor_;
  }
  const SupervisorOutput& output() const
  {
    return output_;
  }
  // What the pilot reads on the transmitter.
  const PilotScreen& screen() const
  {
    return screen_;
  }
  const Autopilot& autopilot() const
  {
    return autopilot_;
  }
  Fault fault() const
  {
    return sensors_.fault();
  }
  Vec3 wind() const;
  const Touchdown& touchdown() const
  {
    return touchdown_;
  }

private:
  void step_supervisor();
  void step_autopilot_link();
  void step_servos();
  void step_turn_in_hand();
  void step_throw();
  void step_slide();
  void step_wind();
  std::array<Vec3, 5> outline() const;
  void check_ground();
  void check_obstacles();

  Aircraft aircraft_{};
  Supervisor supervisor_{};
  SupervisorOutput output_{};
  CrsfParser autopilot_parser_{};
  Telemetry telemetry_{};
  PilotScreen screen_;
  Autopilot autopilot_{};
  Sensors sensors_;
  ForwardCamera camera_;
  bool camera_on_ = false;
  std::vector<Obstacle> obstacles_;
  Vec3 throw_velocity_{0, 0, 0};   // when it leaves the hand
  Controls wanted_{}, controls_{}; // what the servos are told, and where they are
  Channels channels_{};
  Touchdown touchdown_{};
  Mission mission_ = example_mission();
  bool has_mission_ = true;
  Airframe airframe_ = Airframe::Span50;
  Phase phase_ = Phase::Ready;
  bool radio_on_ = true;
  double motor_dip_ = kMotorDip;
  double mean_wind_ = 0;
  double rising_air_ = 0, wanted_rising_air_ = 0;
  double heading_ = 0, wanted_heading_ = 0; // degrees, in the hand
  double wing_twist_ = 0, fin_angle_ = 0;   // rad
  Vec3 gust_{0, 0, 0};
  Noise noise_;
  double pending_ms_ = 0;
  std::uint32_t now_ms_ = 0;
  std::uint32_t flown_ms_ = 0;
};
