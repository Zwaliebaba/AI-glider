// Imitates the sensors of board 2, with noise, delays and faults. Values are typical for the
// kind of sensor; the real chips are chosen when board 2 is designed.
#pragma once

#include <array>
#include <cstdint>
#include <deque>

extern "C"
{
#include "flight/autopilot.h"
#include "sim/aircraft.h"
}

#include "noise.h"

// Silent, a blocked tube that reads nothing, or a sensor that repeats its last reading forever.
enum class Fault
{
  None,
  Gnss,
  Airspeed,
  Barometer,
  Compass,
  Inertial,
  GnssStuck,
  AirspeedStuck,
  BarometerStuck,
  CompassStuck,
  AirspeedLow, // half blocked: reads 30% too low
  Count
};

class Sensors
{
public:
  explicit Sensors(unsigned seed);

  // Call after every simulated millisecond, also before the launch and after the landing.
  void step(const AircraftState& state, Vec3 start, Vec3 wind, double throttle, double battery_left, std::uint32_t now_ms,
            Autopilot& autopilot);

  void set_fault(Fault fault)
  {
    fault_ = fault;
  }
  Fault fault() const
  {
    return fault_;
  }

private:
  Vec3 noise3(double north, double east, double down);
  Vec3 noise3(double size)
  {
    return noise3(size, size, size);
  }

  Noise noise;
  Fault fault_ = Fault::None;

  // Errors that stay the same during a flight, different for each seed.
  Vec3 gyro_offset_, accel_offset_, compass_offset_;
  double airspeed_scale_, airspeed_offset_;

  Vec3 last_velocity_{0, 0, 0};
  Vec3 accel_sum_{0, 0, 0}, gyro_sum_{0, 0, 0};
  int samples_ = 0;
  Vec3 gnss_wander_{0, 0, 0};
  double pressure_wander_ = 0;
  float last_pressure_ = 0, last_airspeed_ = 0;
  Vec3f last_field_{0, 0, 0};
  GnssFix last_fix_{};
  struct Fix
  {
    std::uint32_t due_ms;
    GnssFix fix;
  };
  std::deque<Fix> fixes_; // on their way: satellite positions arrive late
};
