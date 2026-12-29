// Checks the flight model against physics and against sizing/sizing.py.
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "sim/aircraft.h"

static int g_failures = 0;

static const Controls NEUTRAL = {0};
static const Vec3 CALM = {0, 0, 0};

static void Between(const char* _what, double _value, double _low, double _high)
{
  const int ok = _value >= _low && _value <= _high;
  if (!ok)
    ++g_failures;
  printf("  %-4s %-46s %8.3f  [%g, %g]\n", ok ? "ok" : "FAIL", _what, _value, _low, _high);
}

static Aircraft LaunchAs(AircraftConfig _config, double _speed, double _bankDeg)
{
  Aircraft a;
  AircraftInit(&a, &_config);
  a.state.velocity = MakeVec3(_speed, 0, 0);
  a.state.attitude = QuatFromEuler(DegToRad(_bankDeg), 0, 0);
  return a;
}

static Aircraft Launch(double _speed, double _bankDeg)
{
  return LaunchAs(Aircraft50cmConfig(), _speed, _bankDeg);
}

static void Fly(Aircraft* _a, Controls _controls, double _seconds, Vec3 _wind, double _dt)
{
  const long steps = lround(_seconds / _dt);
  for (long i = 0; i < steps; ++i)
    AircraftStep(_a, &_controls, _wind, _dt);
}

static Controls Rudder(double _degrees)
{
  const Controls c = {.rudder = DegToRad(_degrees)};
  return c;
}

static double Airspeed(const Aircraft* _a)
{
  return Vec3Norm(_a->state.velocity);
}
static double BankDeg(const Aircraft* _a)
{
  return RadToDeg(QuatRoll(_a->state.attitude));
}

static void GlideMatchesSizing(void)
{
  Aircraft a = Launch(6, 0);
  Fly(&a, NEUTRAL, 60, CALM, 0.002);
  const Vec3 v = a.state.velocity;
  Between("trim airspeed (sizing: 6.2), m/s", Airspeed(&a), 5.8, 6.5);
  Between("glide ratio (sizing: 7.0 to 9.3)", hypot(v.x, v.y) / v.z, 6.5, 9.3);
  Between("roll stays zero by symmetry, deg", fabs(BankDeg(&a)), 0, 0.01);
}

static void LevelsItself(void)
{
  Aircraft a = Launch(6, 45);
  Fly(&a, NEUTRAL, 30, CALM, 0.002);
  Between("bank 30 s after a 45 deg upset, deg", fabs(BankDeg(&a)), 0, 1);
}

static void RudderTurns(void)
{
  Aircraft right = Launch(6, 0), left = Launch(6, 0);
  Fly(&right, Rudder(2), 5, CALM, 0.002);
  Fly(&left, Rudder(-2), 5, CALM, 0.002);
  Between("right rudder banks right, deg", BankDeg(&right), 5, 60);
  Between("left turn mirrors right turn, m", fabs(left.state.position.y + right.state.position.y), 0, 1e-6);
}

// The supervisor will hold a small fixed rudder angle if the flight computer stops.
static void FixedRudderFailsafe(void)
{
  Aircraft gentle = Launch(6, 0), steep = Launch(6, 0);
  Fly(&gentle, Rudder(1), 60, CALM, 0.002);
  Fly(&steep, Rudder(5), 60, CALM, 0.002);
  Between("1 deg rudder: bank, deg", BankDeg(&gentle), 3, 15);
  Between("1 deg rudder: airspeed, m/s", Airspeed(&gentle), 5.5, 8);
  Between("5 deg rudder: spiral dive airspeed, m/s", Airspeed(&steep), 12, 30);
}

static void SmallElevatorIsNoDive(void)
{
  const Controls noseDown = {.elevator = DegToRad(-2)};
  Aircraft a = Launch(6, 0);
  Fly(&a, noseDown, 60, CALM, 0.002);
  Between("2 deg down elevator: airspeed, m/s", Airspeed(&a), 6.5, 9);
}

// Climbs like a pilot who keeps the wings level and the speed constant. Hands off, the torque of the
// propeller banks the glider. Returns the climb rate.
static double ClimbAtFullThrottle(Aircraft* _a, double _speed)
{
  double lastingSpeed = 0, lastingPitch = 0, lastingBank = 0, climb = 0;
  for (int i = 0; i < 20000; ++i)
  {
    const AircraftState* s = &_a->state;
    const double tooFast = Airspeed(_a) - _speed, bank = QuatRoll(s->attitude);
    lastingSpeed += 0.03 * tooFast * 0.002;
    const double pitch = Clamp(0.07 * tooFast + lastingSpeed, -0.5, 0.6) - QuatPitch(s->attitude);
    lastingPitch = Clamp(lastingPitch + pitch * 0.002, -0.4, 0.4);
    lastingBank -= 0.3 * bank * 0.002;
    const double steer = Clamp(lastingBank - 0.5 * bank, -0.4, 0.4);
    const bool ailerons = _a->config.aileronEffectiveness > 0;
    const Controls c = {.elevator = Clamp(pitch + lastingPitch - 0.1 * s->rates.y, -0.4, 0.4),
                        .aileron = ailerons ? steer : 0,
                        .rudder = ailerons ? 0 : steer,
                        .throttle = 1};
    AircraftStep(_a, &c, CALM, 0.002);
    if (i >= 15000)
      climb -= s->velocity.z / 5000;
  }
  return climb;
}

static void FullThrottleClimbs(void)
{
  Aircraft a = Launch(6, 0), tired = a;
  Between("full-throttle climb rate, m/s", ClimbAtFullThrottle(&a, 6.4), 1.8, 3.0);
  Between("full-throttle power (sizing: 7 to 12), W", AircraftPower(&a.config, 1, Airspeed(&a)), 7, 12);
  tired.state.energyUsed = 0.9 * tired.config.batteryEnergy;
  Between("the same with 10% battery left, m/s", ClimbAtFullThrottle(&tired, 6.4), 0.4, 1.2);
}

static void ThrustFollowsThePropeller(void)
{
  const AircraftConfig c = AircraftEasystarConfig();
  Between("half speed gives a quarter of the thrust", AircraftThrust(&c, 0.5, 0) / AircraftThrust(&c, 1, 0), 0.249, 0.251);
  Between("too slow for the airspeed it brakes, N", AircraftThrust(&c, 0.2, 10), -1, -0.01);
  Between("stopped it folds, N", AircraftThrust(&c, 0, 10), 0, 0);
  Between("an empty battery stops it", AircraftPropellerSpeed(1, 0), 0, 0);
}

static void MotorMovesTheNose(void)
{
  const Controls full = {.throttle = 1};
  Aircraft high = LaunchAs(AircraftEasystarConfig(), 8, 0);
  Fly(&high, full, 0.3, CALM, 0.001);
  Between("EasyStar, 0.3 s of full throttle: pitch, deg", RadToDeg(QuatPitch(high.state.attitude)), -20, -1);
  Between("  and bank from the torque, deg", BankDeg(&high), -10, -0.1);
}

static double Energy(const Aircraft* _a)
{
  const AircraftState* s = &_a->state;
  const Vec3 inertia = _a->config.inertia, w = s->rates;
  return _a->config.mass * (-SIM_GRAVITY * s->position.z + 0.5 * Vec3Dot(s->velocity, s->velocity)) +
         0.5 * (inertia.x * w.x * w.x + inertia.y * w.y * w.y + inertia.z * w.z * w.z);
}

static void GlidingNeverGainsEnergy(void)
{
  Aircraft a = Launch(8, 30);
  double worst = -1e9, previous = Energy(&a);
  for (int i = 0; i < 15000; ++i)
  {
    const Controls c = {.elevator = DegToRad(8 * sin(i * 0.004)), .rudder = DegToRad(4 * cos(i * 0.003))};
    AircraftStep(&a, &c, CALM, 0.002);
    const double now = Energy(&a);
    worst = fmax(worst, now - previous);
    previous = now;
  }
  Between("largest energy gain per step, uJ", worst * 1e6, -1e9, 0);
}

static void WindOnlyShiftsTheTrack(void)
{
  const Vec3 wind = MakeVec3(-3, 2, 0);
  const Controls c = {.rudder = DegToRad(1), .throttle = 0.3};
  Aircraft still = Launch(6, 0), windy = Launch(6, 0);
  windy.state.velocity = Vec3Add(windy.state.velocity, wind);
  Fly(&still, c, 20, CALM, 0.002);
  Fly(&windy, c, 20, wind, 0.002);
  const Vec3 difference = Vec3Sub(windy.state.position, still.state.position);
  Between("track error after removing wind drift, m", Vec3Norm(Vec3Sub(difference, Vec3Scale(wind, 20))), 0, 1e-6);
}

static void StepSizeIsSmallEnough(void)
{
  Aircraft coarse = Launch(6, 15), fine = Launch(6, 15);
  Fly(&coarse, NEUTRAL, 20, CALM, 0.002);
  Fly(&fine, NEUTRAL, 20, CALM, 0.0005);
  Between("2 ms against 0.5 ms step after 20 s, m", Vec3Norm(Vec3Sub(coarse.state.position, fine.state.position)), 0, 0.01);
}

static void EasystarFlies(void)
{
  const Controls right = {.aileron = DegToRad(5)};
  const AircraftConfig config = AircraftEasystarConfig();
  Aircraft glide = LaunchAs(config, 8, 45);
  Aircraft climb = LaunchAs(config, 8, 0), roll = climb, turn = climb;
  Fly(&glide, NEUTRAL, 60, CALM, 0.002);
  Fly(&roll, right, 1, CALM, 0.002);
  Fly(&turn, Rudder(1), 60, CALM, 0.002);
  const Vec3 v = glide.state.velocity;
  Between("trim airspeed, m/s", Airspeed(&glide), 7.5, 9);
  Between("glide ratio", hypot(v.x, v.y) / v.z, 8, 12);
  Between("bank 60 s after a 45 deg upset, deg", fabs(BankDeg(&glide)), 0, 3);
  Between("1 deg rudder: bank, deg", BankDeg(&turn), 3, 20);
  Between("5 deg right aileron: bank after 1 s, deg", BankDeg(&roll), 5, 30);
  Between("full-throttle climb rate, m/s", ClimbAtFullThrottle(&climb, 8.4), 2.5, 6);
  Between("power at rest (maker: 14 A from 11 V), W", AircraftPower(&config, 1, 0), 130, 175);
}

int main(void)
{
  static const struct
  {
    const char* name;
    void (*run)(void);
  } TESTS[] = {
    {"glide matches sizing", GlideMatchesSizing},
    {"levels itself", LevelsItself},
    {"rudder turns", RudderTurns},
    {"fixed rudder failsafe", FixedRudderFailsafe},
    {"small elevator is no dive", SmallElevatorIsNoDive},
    {"full throttle climbs", FullThrottleClimbs},
    {"thrust follows the propeller", ThrustFollowsThePropeller},
    {"motor moves the nose", MotorMovesTheNose},
    {"gliding never gains energy", GlidingNeverGainsEnergy},
    {"wind only shifts the track", WindOnlyShiftsTheTrack},
    {"step size is small enough", StepSizeIsSmallEnough},
    {"EasyStar 3 flies", EasystarFlies},
  };
  for (size_t i = 0; i < sizeof TESTS / sizeof TESTS[0]; ++i)
  {
    printf("%s\n", TESTS[i].name);
    TESTS[i].run();
  }
  printf("%d failure(s)\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
