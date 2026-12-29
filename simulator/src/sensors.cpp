#include "sensors.h"

#include <algorithm>
#include <cmath>

namespace
{

constexpr double kStep = 0.001; // s
constexpr std::uint32_t kGnssPeriodMs = 100, kGnssDelayMs = 120, kSlowPeriodMs = 20;
constexpr double kMotorDip = 0.15;   // V at full throttle, about 5 A through 30 milliohm
constexpr double kPressure = 101325; // Pa on the ground
constexpr double kAccelRange = 16 * SIM_GRAVITY;
// The Earth's field in the Netherlands points 67 degrees down and 2.5 degrees east of north.
constexpr double kDip = 67, kDeclination = 2.5;

Vec3f narrow(Vec3 v)
{
  return vec3f(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
}

} // namespace

Sensors::Sensors(unsigned seed)
  : noise(seed)
{
  gyro_offset_ = noise3(DegToRad(0.5));
  accel_offset_ = noise3(0.15);
  compass_offset_ = noise3(0.02);
  airspeed_scale_ = 1 + noise(0.03);
  airspeed_offset_ = noise(0.3);
}

// One after the other: inside one call the compiler may choose the order.
Vec3 Sensors::noise3(double north, double east, double down)
{
  const double x = noise(north);
  const double y = noise(east);
  const double z = noise(down);
  return MakeVec3(x, y, z);
}

void Sensors::step(const AircraftState& s, Vec3 start, Vec3 wind, double throttle, double battery_left, std::uint32_t now,
                   Autopilot& autopilot)
{
  Estimator& estimator = autopilot.estimator;

  // The inertial sensor feels every push, also that of the throwing hand. The motor shakes it.
  const Vec3 acceleration = Vec3Scale(Vec3Sub(s.velocity, last_velocity_), 1 / kStep);
  last_velocity_ = s.velocity;
  Vec3 felt = QuatUnrotate(s.attitude, Vec3Sub(acceleration, MakeVec3(0, 0, SIM_GRAVITY)));
  felt =
    MakeVec3(Clamp(felt.x, -kAccelRange, kAccelRange), Clamp(felt.y, -kAccelRange, kAccelRange), Clamp(felt.z, -kAccelRange, kAccelRange));
  accel_sum_ = Vec3Add(accel_sum_, felt);
  gyro_sum_ = Vec3Add(gyro_sum_, s.rates);
  if (++samples_ == ESTIMATOR_PERIOD_MS)
  {
    const Vec3 accel = Vec3Add(Vec3Scale(accel_sum_, 1.0 / samples_), Vec3Add(accel_offset_, noise3(0.05 + 0.5 * throttle)));
    const Vec3 gyro = Vec3Add(Vec3Scale(gyro_sum_, 1.0 / samples_), Vec3Add(gyro_offset_, noise3(DegToRad(0.1 + 0.6 * throttle))));
    const ImuSample sample = {narrow(gyro), narrow(accel)};
    if (fault_ != Fault::Inertial)
      autopilot_imu(&autopilot, &sample, now);
    accel_sum_ = gyro_sum_ = MakeVec3(0, 0, 0);
    samples_ = 0;
  }

  if (now % kGnssPeriodMs == 0)
  {
    // The position wanders slowly by a metre or two, because satellites and air change.
    const double fade = 0.1 / 60, kick = std::sqrt(2 * fade);
    gnss_wander_ = Vec3Add(Vec3Scale(gnss_wander_, 1 - fade), noise3(1.2 * kick, 1.2 * kick, 2.5 * kick));
    const Vec3 position = Vec3Add(Vec3Sub(s.position, start), Vec3Add(gnss_wander_, noise3(0.2)));
    const Vec3 velocity = Vec3Add(s.velocity, noise3(0.08, 0.08, 0.15));
    GnssFix fix{};
    fix.north = static_cast<float>(position.x);
    fix.east = static_cast<float>(position.y);
    fix.height = static_cast<float>(-position.z);
    fix.velocity = narrow(velocity);
    fixes_.push_back({now + kGnssDelayMs, fix});
  }
  if (!fixes_.empty() && fixes_.front().due_ms == now)
  {
    if (fault_ != Fault::GnssStuck)
      last_fix_ = fixes_.front().fix;
    if (fault_ != Fault::Gnss)
      estimator_gnss(&estimator, &last_fix_);
    fixes_.pop_front();
  }

  if (now % kSlowPeriodMs != 0)
    return;
  const Vec3 air = QuatUnrotate(s.attitude, Vec3Sub(s.velocity, wind));
  const double fade = 0.02 / 300;
  pressure_wander_ += -pressure_wander_ * fade + noise(8 * std::sqrt(2 * fade));
  const double pressure = kPressure + s.position.z * SIM_AIR_DENSITY * SIM_GRAVITY + pressure_wander_ + noise(1.5);
  if (fault_ != Fault::BarometerStuck)
    last_pressure_ = static_cast<float>(pressure);
  if (fault_ != Fault::Barometer)
    estimator_barometer(&estimator, last_pressure_);

  // The motor makes the voltage dip.
  autopilot_battery(&autopilot, static_cast<float>(AircraftCellVoltage(battery_left) - kMotorDip * throttle * throttle));

  // A blocked tube keeps the static pressure and reads nothing.
  const double dynamic = fault_ == Fault::Airspeed ? 0 : 0.5 * SIM_AIR_DENSITY * std::max(0.0, air.x) * Vec3Norm(air);
  const double passes = fault_ == Fault::AirspeedLow ? 0.7 * 0.7 : 1;
  const double tube = passes * dynamic * airspeed_scale_ + airspeed_offset_ + noise(0.5);
  if (fault_ != Fault::AirspeedStuck)
    last_airspeed_ = static_cast<float>(tube);
  estimator_airspeed(&estimator, last_airspeed_);

  const Vec3 field = MakeVec3(std::cos(DegToRad(kDip)) * std::cos(DegToRad(kDeclination)),
                              std::cos(DegToRad(kDip)) * std::sin(DegToRad(kDeclination)), std::sin(DegToRad(kDip)));
  const Vec3 disturbed = Vec3Add(Vec3Add(QuatUnrotate(s.attitude, field), compass_offset_),
                                 Vec3Add(MakeVec3(0.03 * throttle, 0, 0.03 * throttle), noise3(0.01)));
  if (fault_ != Fault::CompassStuck)
    last_field_ = narrow(disturbed);
  if (fault_ != Fault::Compass)
    estimator_compass(&estimator, last_field_);
}
