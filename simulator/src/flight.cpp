#include "flight.h"

#include <algorithm>
#include <iterator>

namespace
{

constexpr double kStep = 0.001; // s
constexpr std::uint32_t kRadioPeriodMs = 20, kSupervisorPeriodMs = 5;
constexpr std::uint16_t kBoard1SupplyMv = 5000;
constexpr std::uint32_t kStatusPeriodMs = 20, kAutopilotPeriodMs = 10, kThrowMs = 300;
constexpr double kLaunchSpeed = 7.5, kThrowPitch = 3;        // m/s, degrees
constexpr double kServoLag = 0.04;                           // s
constexpr double kLiftChange = 0.5;                          // m/s per second
constexpr double kTurnInHand = 60;                           // degrees per second
constexpr double kStopSinking = 80, kGrass = 6, kWreck = 80; // m/s^2, how fast the ground stops it

// Outputs of the supervisor: S1 drives the ailerons, S2 the elevator and S3 the rudder.
constexpr int kAileronServo = 0, kElevatorServo = 1, kRudderServo = 2;

AircraftConfig config_of(Airframe airframe)
{
  return airframe == Airframe::Span50 ? Aircraft50cmConfig() : AircraftEasystarConfig();
}

// A clean landing sinks less than from a drop of 10 cm. A drop of half a metre breaks foam.
// These limits are guesses until real landings have been logged.
constexpr double kCleanSink = 1.4, kCrashSink = 3.0;   // m/s
constexpr double kCleanSpeed = 1.3, kCrashSpeed = 1.9; // times the glide speed, over the ground
constexpr double kCrashBank = 45, kCrashPitch = -25;   // degrees
double glide_speed(Airframe airframe)
{
  return airframe == Airframe::Span50 ? 5.9 : 8.2;
} // m/s

// Full servo travel of 500 microseconds moves a surface to its mechanical limit.
double deflection(std::uint16_t us, double limit)
{
  return (us - 1500) / 500.0 * limit;
}

Vec3 hand_position()
{
  return MakeVec3(0, 0, -Flight::kLaunchHeight);
}

} // namespace

Mission example_mission()
{
  Mission m{};
  const Waypoint route[] = {{{115, -80}, 35}, {{120, 60}, 45}, {{40, 80}, 40}, {{-15, -70}, 30}};
  const GroundPoint area[] = {{170, -130}, {170, 130}, {-70, 130}, {-70, -130}};
  m.routeCount = static_cast<int>(std::size(route));
  std::copy(std::begin(route), std::end(route), m.route);
  m.areaCount = static_cast<int>(std::size(area));
  std::copy(std::begin(area), std::end(area), m.area);
  m.home = {{50, 0}, 30};
  return m;
}

Mission low_mission()
{
  Mission m = example_mission();
  for (int i = 0; i < m.routeCount; ++i)
    m.route[i].height = 12;
  return m;
}

Flight::Flight(unsigned seed)
  : sensors_(seed + 1),
    camera_(seed + 2),
    noise_(seed)
{
  SupervisorConfig config = SupervisorDefaultConfig();
  // Both gliders reach 25 degrees of rudder at full travel, so 1 degree is 20 microseconds.
  config.fallbackUs[kRudderServo] = 1520;
  // On the real board this stays off until stage 9.
  config.autopilotAllowed = true;
  supervisor_.config = config;
  channels_.fill(0);
  channels_[THROTTLE] = channels_[ARM] = channels_[AUTOPILOT] = -1;
  reset();
}

void Flight::reset()
{
  AircraftConfig config = config_of(airframe_);
  config.wingTwist = wing_twist_;
  config.finAngle = fin_angle_;
  AircraftInit(&aircraft_, &config);
  motor_dip_ = kMotorDip;
  aircraft_.state.position = hand_position();
  aircraft_.state.attitude = QuatFromEuler(0, DegToRad(kThrowPitch), DegToRad(heading_));
  controls_ = wanted_ = {};
  // The glider is switched on again. The supervisor therefore wants to see the arm switch move, and
  // the flight computer starts by lying still.
  SupervisorConfig supervisor = airframe_ == Airframe::Span50 ? SupervisorOneCellConfig() : SupervisorDefaultConfig();
  supervisor.autopilotAllowed = supervisor_.config.autopilotAllowed;
  std::copy(std::begin(supervisor_.config.fallbackUs), std::end(supervisor_.config.fallbackUs), supervisor.fallbackUs);
  SupervisorInit(&supervisor_, &supervisor, now_ms_);
  TelemetryInit(&telemetry_, now_ms_);
  screen_ = {};
  CrsfParserInit(&autopilot_parser_);
  const ControlConfig control = airframe_ == Airframe::Span50 ? Control50cmConfig() : ControlEasystarConfig();
  AutopilotInit(&autopilot_, &control);
  if (has_mission_)
    AutopilotSetMission(&autopilot_, &mission_);
  sensors_.set_fault(Fault::None);
  camera_.restart();
  phase_ = Phase::Ready;
  flown_ms_ = 0;
  touchdown_ = {};
  step_supervisor();
}

bool Flight::set_mission(const Mission& mission)
{
  if (!AutopilotSetMission(&autopilot_, &mission))
    return false;
  mission_ = mission;
  has_mission_ = true;
  return true;
}

void Flight::remove_mission()
{
  has_mission_ = false;
  reset();
}

void Flight::set_airframe(Airframe airframe)
{
  airframe_ = airframe;
  reset();
}

void Flight::launch()
{
  if (phase_ != Phase::Ready)
    return;
  aircraft_.state.rates = MakeVec3(0, 0, 0);
  throw_velocity_ = Vec3Add(wind(), QuatRotate(aircraft_.state.attitude, MakeVec3(kLaunchSpeed, 0, 0)));
  phase_ = Phase::Flying;
}

void Flight::set_crooked(double wing_twist_degrees, double fin_degrees)
{
  wing_twist_ = DegToRad(wing_twist_degrees);
  fin_angle_ = DegToRad(fin_degrees);
  reset();
}

// The sensors must feel the turn, so it takes time.
void Flight::step_turn_in_hand()
{
  const double left = std::remainder(wanted_heading_ - heading_, 360);
  const double turn = Clamp(left, -kTurnInHand * kStep, kTurnInHand * kStep);
  heading_ += turn;
  AircraftState& s = aircraft_.state;
  s.attitude = QuatFromEuler(0, DegToRad(kThrowPitch), DegToRad(heading_));
  s.rates = QuatUnrotate(s.attitude, MakeVec3(0, 0, DegToRad(turn) / kStep));
}

// The hand accelerates the glider evenly. The sensors feel that, as in reality.
void Flight::step_throw()
{
  AircraftState& s = aircraft_.state;
  s.velocity = Vec3Scale(throw_velocity_, static_cast<double>(flown_ms_) / kThrowMs);
  s.position = Vec3Add(s.position, Vec3Scale(s.velocity, kStep));
}

double Flight::airspeed() const
{
  if (phase_ != Phase::Flying)
    return 0;
  return Vec3Norm(Vec3Sub(aircraft_.state.velocity, wind()));
}

double Flight::battery_left() const
{
  return AircraftBatteryLeft(&aircraft_);
}

// The motor makes the voltage dip.
double Flight::cell_voltage() const
{
  return AircraftCellVoltage(battery_left()) - motor_dip_ * controls_.throttle * controls_.throttle;
}

void Flight::set_battery(double left, double motor_dip)
{
  aircraft_.state.energyUsed = (1 - left) * aircraft_.config.batteryEnergy;
  motor_dip_ = motor_dip;
}

// Wind grows with height, as over open grassland.
Vec3 Flight::wind() const
{
  const double height_now = std::max(0.5, height());
  const double profile = std::log(height_now / 0.03) / std::log(10 / 0.03);
  const double rising = rising_air_ * std::min(1.0, height_now / 20);
  return Vec3Add(MakeVec3(-mean_wind_ * profile, 0, -rising), gust_);
}

// Gusts wander randomly and fade over about two seconds.
void Flight::step_wind()
{
  const double fade = kStep / 2.0, kick = std::sqrt(2 * fade) * mean_wind_;
  gust_.x += -gust_.x * fade + noise_(0.20 * kick);
  gust_.y += -gust_.y * fade + noise_(0.20 * kick);
  gust_.z += -gust_.z * fade + noise_(0.08 * kick);
  rising_air_ += Clamp(wanted_rising_air_ - rising_air_, -kLiftChange * kStep, kLiftChange * kStep);
}

// Sends the sticks through the same bytes and code as on the real board.
void Flight::step_supervisor()
{
  if (radio_on_ && now_ms_ % kRadioPeriodMs == 0)
  {
    std::uint16_t raw[CrsfChannels];
    std::fill(std::begin(raw), std::end(raw), std::uint16_t{992});
    for (int i = 0; i < CHANNEL_COUNT; ++i)
    {
      const double us = 1500 + 512 * Clamp(channels_[static_cast<std::size_t>(i)], -1, 1);
      raw[i] = CrsfUsToRaw(static_cast<std::uint16_t>(std::lround(us)));
    }
    std::uint8_t wire[CrsfChannelsFrame];
    CrsfEncodeChannels(raw, wire);
    CrsfParser parser;
    CrsfParserInit(&parser);
    CrsfFrame frame;
    for (const std::uint8_t byte : wire)
    {
      if (CrsfParserFeed(&parser, byte, &frame))
      {
        SupervisorRadioFrame(&supervisor_, &frame, now_ms_);
      }
    }
  }
  if (now_ms_ % kSupervisorPeriodMs != 0)
    return;
  // The small glider's board hangs on its single cell. The EasyStar carries board 1, on 5 V.
  const auto supply_mv = airframe_ == Airframe::Span50 ? static_cast<std::uint16_t>(1000 * cell_voltage()) : kBoard1SupplyMv;
  output_ = SupervisorUpdate(&supervisor_, supply_mv, now_ms_);
  std::uint8_t telemetry[CrsfMaxFrame];
  const std::size_t size = TelemetryNextFrame(&telemetry_, &supervisor_, now_ms_, telemetry);
  if (radio_on_)
    screen_.Receive(telemetry, size);
  const double limit = aircraft_.config.maxDeflection;
  // Pushing the stick forward gives longer pulses and must lower the nose.
  wanted_.elevator = -deflection(output_.servoUs[kElevatorServo], limit);
  wanted_.aileron = deflection(output_.servoUs[kAileronServo], limit);
  wanted_.rudder = deflection(output_.servoUs[kRudderServo], limit);
  controls_.throttle = battery_left() > 0 ? (output_.motorUs - 1000) / 1000.0 : 0;
}

// The two boards talk through the same bytes and code as over the real wire.
void Flight::step_autopilot_link()
{
  std::uint8_t wire[CrsfChannelsFrame];
  if (now_ms_ % kStatusPeriodMs == 0)
  {
    SupervisorStatusFrame(&supervisor_, wire);
    for (const std::uint8_t byte : wire)
      AutopilotSupervisorByte(&autopilot_, byte);
  }
  // The flight computer sends from its control loop, so a silent inertial sensor silences it.
  if (now_ms_ % kAutopilotPeriodMs == 0 && fault() != Fault::Inertial)
  {
    AutopilotFrame(&autopilot_, wire);
    CrsfFrame frame;
    for (const std::uint8_t byte : wire)
    {
      if (CrsfParserFeed(&autopilot_parser_, byte, &frame))
      {
        SupervisorAutopilotFrame(&supervisor_, &frame, now_ms_);
        TelemetryAutopilotFrame(&telemetry_, &frame, now_ms_);
      }
    }
  }
}

// A small servo needs about a tenth of a second for a movement.
void Flight::step_servos()
{
  const double share = kStep / kServoLag;
  controls_.elevator += (wanted_.elevator - controls_.elevator) * share;
  controls_.aileron += (wanted_.aileron - controls_.aileron) * share;
  controls_.rudder += (wanted_.rudder - controls_.rudder) * share;
}

// The nose, belly, tail and both wing tips in body axes.
std::array<Vec3, 5> Flight::outline() const
{
  const Panel& tip = aircraft_.panels[WingPanelsPerHalf - 1];
  const double scale = aircraft_.config.span / 0.8;
  return {MakeVec3(0.13 * scale, 0, 0.02), MakeVec3(0, 0, 0.04), MakeVec3(-aircraft_.config.tailArm - 0.05, 0, 0.01),
          MakeVec3(0, tip.position.y, tip.position.z), MakeVec3(0, -tip.position.y, tip.position.z)};
}

void Flight::check_obstacles()
{
  const AircraftState& s = aircraft_.state;
  const double reach = aircraft_.config.span;
  for (const Obstacle& o : obstacles_)
  {
    const double size = 1.5 * o.radius + reach;
    if (std::fabs(o.north - s.position.x) > size || std::fabs(o.east - s.position.y) > size)
      continue;
    for (const Vec3& point : outline())
    {
      if (!o.contains(Vec3Add(s.position, QuatRotate(s.attitude, point))))
        continue;
      touchdown_.sink = s.velocity.z;
      touchdown_.ground_speed = std::hypot(s.velocity.x, s.velocity.y);
      touchdown_.distance = std::hypot(s.position.x, s.position.y);
      touchdown_.in_the_air = true;
      phase_ = Phase::Crashed;
      aircraft_.state.rates = MakeVec3(0, 0, 0);
      return;
    }
  }
}

void Flight::check_ground()
{
  const AircraftState& s = aircraft_.state;
  const std::array<Vec3, 5> points = outline();
  double lowest = -1e9;
  std::size_t first = 0;
  for (std::size_t i = 0; i < points.size(); ++i)
  {
    const double z = s.position.z + QuatRotate(s.attitude, points[i]).z;
    if (z > lowest)
      lowest = z, first = i;
  }
  if (lowest < 0)
    return;

  const double ground_speed = std::hypot(s.velocity.x, s.velocity.y);
  touchdown_.sink = s.velocity.z;
  touchdown_.ground_speed = ground_speed;
  touchdown_.wing_tip_first = first >= 3;
  touchdown_.hard = s.velocity.z > kCleanSink;
  touchdown_.fast = ground_speed > kCleanSpeed * glide_speed(airframe_);
  touchdown_.distance = std::hypot(s.position.x, s.position.y);
  const bool whole = s.velocity.z < kCrashSink && ground_speed < kCrashSpeed * glide_speed(airframe_) &&
                     std::fabs(RadToDeg(QuatRoll(s.attitude))) < kCrashBank && RadToDeg(QuatPitch(s.attitude)) > kCrashPitch;
  phase_ = whole ? Phase::Landed : Phase::Crashed;
  aircraft_.state.rates = MakeVec3(0, 0, 0);
  aircraft_.state.position.z -= lowest;
}

// Slides to a stop, so that the accelerometer feels the landing as in reality.
void Flight::step_slide()
{
  AircraftState& s = aircraft_.state;
  const auto slow = [](double& speed, double rate) { speed -= Clamp(speed, -rate * kStep, rate * kStep); };
  slow(s.velocity.z, kStopSinking);
  double ground_speed = std::hypot(s.velocity.x, s.velocity.y);
  if (ground_speed <= 0)
    return;
  const double before = ground_speed;
  slow(ground_speed, phase_ == Phase::Landed ? kGrass : kWreck);
  s.velocity.x *= ground_speed / before;
  s.velocity.y *= ground_speed / before;
  s.position.x += s.velocity.x * kStep;
  s.position.y += s.velocity.y * kStep;
}

void Flight::advance(double seconds)
{
  pending_ms_ += seconds * 1000;
  while (pending_ms_ >= 1)
  {
    pending_ms_ -= 1;
    ++now_ms_;
    step_wind();
    step_autopilot_link();
    step_supervisor();
    step_servos();
    if (phase_ == Phase::Ready)
    {
      step_turn_in_hand();
    }
    else if (phase_ != Phase::Flying)
    {
      step_slide();
    }
    else
    {
      ++flown_ms_;
      if (flown_ms_ <= kThrowMs)
        step_throw();
      else
        AircraftStep(&aircraft_, &controls_, wind(), kStep);
      check_ground();
      if (phase_ == Phase::Flying)
        check_obstacles();
    }
    sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, cell_voltage(), now_ms_, autopilot_);
    if (camera_on_)
      camera_.step(aircraft_.state, obstacles_, now_ms_, autopilot_);
  }
}
