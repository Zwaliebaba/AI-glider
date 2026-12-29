// Flies the real autopilot software on simulated sensors, in wind and with broken sensors.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "fly.h"

namespace
{

struct Range
{
  double low = 1e9, high = -1e9;
  void add(double v)
  {
    low = std::min(low, v), high = std::max(high, v);
  }
};

struct Watch
{
  Range height, speed, bank;
  double attitude_error = 0, height_error = 0, speed_error = 0, position_error = 0;
};

Watch watch(Flight& flight, double seconds)
{
  Watch w;
  for (int i = 0; i < seconds * 50 && flight.phase() == Phase::Flying; ++i)
  {
    flight.advance(0.02);
    const AircraftState& s = flight.aircraft().state;
    const Estimator& e = flight.autopilot().estimator;
    w.height.add(height(flight));
    w.speed.add(flight.airspeed());
    w.bank.add(roll(flight));
    const double tilt =
      std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude));
    w.attitude_error = std::max(w.attitude_error, rad_to_deg(tilt));
    w.height_error = std::max(w.height_error, std::fabs(static_cast<double>(estimator_height(&e)) - height(flight)));
    w.speed_error = std::max(w.speed_error, std::fabs(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed()));
    w.position_error = std::max(w.position_error, std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                                             static_cast<double>(e.state.position.y) - s.position.y));
  }
  return w;
}

void holds(Airframe airframe, double wind, unsigned seed)
{
  Flight f(seed);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(wind);
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(0.1);
  if (verbose)
    std::printf("%s, wind %.0f m/s, seed %u\n", airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3", wind, seed);
  check("autopilot flies", f.supervisor().mode == MODE_AUTOPILOT);
  f.advance(15);
  const double target = static_cast<double>(f.autopilot().target.height);
  Watch w = watch(f, 60);
  check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  const double gust = wind;
  between("level: lowest height, m", w.height.low - target, -2.5 - 0.5 * gust, 2.5);
  between("level: highest height, m", w.height.high - target, -2.5, 2.5 + 0.5 * gust);
  between("level: lowest speed, share of cruise", w.speed.low / cruise(f), 0.85 - 0.06 * gust, 1.1);
  between("level: highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.15 + 0.08 * gust);
  between("level: bank to the left, deg", w.bank.low, -5 - 2 * gust, 5);
  between("level: bank to the right, deg", w.bank.high, -5, 5 + 2 * gust);
  between("estimate: attitude error, deg", w.attitude_error, 0, 4 + 0.5 * gust);
  between("estimate: speed error, m/s", w.speed_error, 0, 0.9 + 0.35 * gust);
  between("estimate: height error, m", w.height_error, 0, 2.5);
  between("estimate: position error, m", w.position_error, 0, 7);

  // Right stick for a moment, then a circle without hands.
  c[ROLL] = c[YAW] = 0.35;
  f.set_channels(c);
  while (f.autopilot().target.bank < radians(20))
    f.advance(0.02);
  c[ROLL] = c[YAW] = 0;
  f.set_channels(c);
  f.advance(8);
  w = watch(f, 60);
  check("circles", f.phase() == Phase::Flying);
  const double bank = degrees(f.autopilot().target.bank);
  between("circle: least bank, deg", w.bank.low - bank, -5 - 2.5 * gust, 5);
  between("circle: most bank, deg", w.bank.high - bank, -5, 5 + 2.5 * gust);
  between("circle: lowest height, m", w.height.low - target, -3 - 0.5 * gust, 3);
  between("circle: highest height, m", w.height.high - target, -3, 3 + 0.5 * gust);
  between("circle: attitude error, deg", w.attitude_error, 0, 4 + 0.7 * gust);

  // Stick back: climb.
  c[PITCH] = -0.35;
  f.set_channels(c);
  f.advance(5);
  c[PITCH] = 0;
  f.set_channels(c);
  f.advance(15);
  check("stick back climbs", height(f) > target + 2);

  // The pilot takes over at once.
  c[AUTOPILOT] = -1;
  f.set_channels(c);
  f.advance(0.1);
  check("pilot takes over", f.supervisor().mode == MODE_PILOT);
}

// A beginner switches it on because the glider is already in trouble.
void rescues(Airframe airframe, double yaw_stick)
{
  Flight f(13);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(2);
  Channels c = sticks_after_climb(f);
  c[AUTOPILOT] = -1;
  c[YAW] = c[ROLL] = yaw_stick;
  f.set_channels(c);
  while (std::fabs(roll(f)) < 50 && f.phase() == Phase::Flying)
    f.advance(0.02);
  if (verbose)
    std::printf("rescue from %.0f deg of bank\n", roll(f));
  const double start = f.height();
  c[AUTOPILOT] = 1;
  c[YAW] = c[ROLL] = 0;
  f.set_channels(c);
  f.advance(4);
  const Watch w = watch(f, 20);
  check("takes over in a steep turn", f.supervisor().mode == MODE_AUTOPILOT && f.phase() == Phase::Flying);
  between("  largest bank after 4 s, deg", std::max(-w.bank.low, w.bank.high), 20, 40);
  between("  height lost, m", start - w.height.low, -5, 15);
}

void broken_sensor(Airframe airframe, Fault fault, bool keeps_flying)
{
  Flight f(11);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(2);
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(20);
  f.set_fault(fault);
  const Watch w = watch(f, 60);
  if (verbose)
    std::printf("fault %d, %s\n", static_cast<int>(fault), airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3");
  if (!keeps_flying)
  {
    check("supervisor falls back", f.supervisor().mode == MODE_FALLBACK || f.phase() != Phase::Flying);
    check("motor off", f.controls().throttle == 0);
    return;
  }
  check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  static const Sensor broken[] = {SENSOR_GNSS, SENSOR_AIRSPEED, SENSOR_BAROMETER, SENSOR_COMPASS};
  const int kind = static_cast<int>(fault) - static_cast<int>(fault > Fault::Inertial ? Fault::GnssStuck : Fault::Gnss);
  check("notices it", !estimator_sensor_ok(&f.autopilot().estimator, broken[kind]));
  between("lowest speed, share of cruise", w.speed.low / cruise(f), 0.7, 1.1);
  // Without the tube it flies 15% faster on purpose, and knows its speed less well.
  between("highest speed, share of cruise", w.speed.high / cruise(f), 0.9,
          fault == Fault::Airspeed || fault == Fault::AirspeedStuck ? 1.6 : 1.35);
  between("height range, m", w.height.high - w.height.low, 0, 9);
  between("largest bank, deg", std::max(-w.bank.low, w.bank.high), 0, 15);
  between("attitude error, deg", w.attitude_error, 0, 8);
}

// The tube reads nothing while the wind comes from behind. That once made it count as blocked.
void downwind_throw(Airframe airframe, unsigned seed)
{
  if (verbose)
    std::printf("downwind throw, seed %u\n", seed);
  Flight f(seed);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(4);
  f.set_launch_heading(180);
  f.set_channels(sticks_after_climb(f, 10));
  f.advance(1);
  const Watch w = watch(f, 40);
  check("autopilot flies", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  check("the tube still counts", estimator_sensor_ok(&f.autopilot().estimator, SENSOR_AIRSPEED));
  between("speed error, m/s", w.speed_error, 0, 2.5);
}

// A stopped motor is not enough to come down when the air rises faster than the glider sinks.
void rising_air(Airframe airframe, unsigned seed)
{
  if (verbose)
    std::printf("rising air, seed %u\n", seed);
  Flight f(seed);
  f.set_airframe(airframe);
  f.set_wind(2);
  Channels c = sticks_after_climb(f);
  c[TASK] = -1; // home, with borders
  f.set_channels(c);
  f.advance(20);
  f.set_rising_air(1.5);
  Watch w = watch(f, 180);
  check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  between("highest, m", w.height.high, 28, 60);
  between("lowest speed, share of cruise", w.speed.low / cruise(f), 0.65, 1.1);
  between("highest speed, share of cruise", w.speed.high / cruise(f), 1.2, 2);
  f.set_radio(false);
  f.advance(400);
  check("comes down without a radio", f.phase() == Phase::Landed);
}

// Rounding errors build up slowly, so one flight must last long.
void long_flight()
{
  Flight f(21);
  f.set_airframe(Airframe::EasyStar);
  f.remove_mission();
  f.set_wind(3);
  f.set_channels(sticks_after_climb(f));
  f.advance(10 * 60);
  const Watch w = watch(f, 60);
  if (verbose)
    std::printf("eleven minutes\n");
  check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  between("attitude error, deg", w.attitude_error, 0, 5);
  between("height range, m", w.height.high - w.height.low, 0, 8);
}

void radio_loss(Airframe airframe)
{
  if (verbose)
    std::printf("radio loss\n");
  Flight f(5);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(2);
  const Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(10);
  f.set_radio(false);
  f.advance(1);
  check("autopilot keeps control", f.supervisor().mode == MODE_AUTOPILOT);
  check("motor off", f.controls().throttle == 0);
  f.advance(120);
  check("lands softly", landed_softly(f));
  f.set_radio(true);
  f.advance(3);
  check("motor stays off on the ground", f.controls().throttle == 0);
}

void refuses(Airframe airframe)
{
  if (verbose)
    std::printf("refuses\n");
  Flight f(3);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  Channels c{};
  c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
  f.set_channels(c);
  f.advance(1);
  check("aligns first", f.autopilot().status == AUTOPILOT_ALIGNING);
  f.advance(3);
  check("not in the hand", f.autopilot().status == AUTOPILOT_LANDED || f.autopilot().status == AUTOPILOT_TOO_LOW);
  c[AUTOPILOT] = 1;
  f.set_channels(c);
  f.advance(0.2);
  check("pilot keeps control", f.supervisor().mode == MODE_PILOT);
}

// A sensor that is dead before the launch must be reported, not waited for.
void broken_at_start(Airframe airframe, Fault fault)
{
  if (verbose)
    std::printf("fault %d before the start\n", static_cast<int>(fault));
  Flight f(19);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_fault(fault);
  f.advance(3);
  check("reports the fault", f.autopilot().status == AUTOPILOT_SENSOR_FAULT);
  f.advance(600);
  check("keeps reporting it", f.autopilot().status == AUTOPILOT_SENSOR_FAULT);
  f.set_fault(Fault::None);
  f.advance(4.5);
  check("starts when the sensor works again", f.autopilot().estimator.aligned);
  between("  height, m", static_cast<double>(estimator_height(&f.autopilot().estimator)), -2, 2);

  f.reset();
  f.set_fault(fault);
  f.advance(3);
  f.reset();
  f.advance(3);
  check("a reset repairs it", f.fault() == Fault::None && f.autopilot().estimator.aligned);
}

void two_broken_sensors(Airframe airframe)
{
  // The simulator breaks one sensor at a time, but a tube counts as failed for a while after it is clear.
  Flight f(17);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(5);
  f.set_fault(Fault::Airspeed);
  f.advance(5);
  check("airspeed tube recognised as failed", f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed);
  f.set_fault(Fault::Gnss);
  f.advance(5);
  check("without speed it gives up", f.supervisor().mode == MODE_FALLBACK && f.controls().throttle == 0);
  c[ROLL] = c[YAW] = 0.3;
  f.set_channels(c);
  f.advance(0.2);
  check("a stick gives the pilot control", f.supervisor().mode == MODE_PILOT);
}

// The faults of a flight by Stefan on 2026-12-26, in the same order and at the same moments. The tube
// was clear again after two seconds, but was ignored until the end.
void tube_comes_back(unsigned seed)
{
  if (verbose)
    std::printf("airspeed tube blocked for a moment, seed %u\n", seed);
  Flight f(seed);
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(20);
  c[TASK] = 1; // the route
  f.set_channels(c);
  f.advance(11.7);
  f.set_fault(Fault::Gnss);
  f.advance(1.6);
  f.set_fault(Fault::Airspeed);
  f.advance(2.3);
  const Estimator& e = f.autopilot().estimator;
  check("the blocked tube is ignored", !estimator_sensor_ok(&e, SENSOR_AIRSPEED));
  f.set_fault(Fault::Barometer);
  f.advance(1.4);
  f.set_fault(Fault::Compass);
  f.advance(1);
  check("it does not count again at once", !estimator_sensor_ok(&e, SENSOR_AIRSPEED));
  f.advance(10);
  check("it counts again within 13 s", estimator_sensor_ok(&e, SENSOR_AIRSPEED));
  const Watch w = watch(f, 10);
  check("autopilot flies", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  between("highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.25);
  between("speed error, m/s", w.speed_error, 0, 0.9);
  f.set_fault(Fault::Airspeed);
  f.advance(4);
  check("blocked again, it is ignored again", !estimator_sensor_ok(&e, SENSOR_AIRSPEED));
}

// On a straight line it cannot notice that it misjudges the wind. It once flew ever faster with the
// nose down, until full throttle no longer held the height.
void straight_without_tube(double wind, double gust, unsigned seed)
{
  if (verbose)
    std::printf("straight on without the tube, wind %.0f m/s and %.0f more, seed %u\n", wind, gust, seed);
  Flight f(seed);
  f.remove_mission(); // no borders
  f.set_wind(wind);
  f.set_channels(sticks_after_climb(f));
  f.advance(20);
  f.set_fault(Fault::Airspeed);
  f.set_wind(wind + gust);
  f.advance(5);
  check("the blocked tube is ignored", !estimator_sensor_ok(&f.autopilot().estimator, SENSOR_AIRSPEED));
  const double target = static_cast<double>(f.autopilot().target.height);
  const Watch w = watch(f, 150);
  check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  between("lowest height, m", w.height.low - target, -8, 3);
  between("highest speed, share of cruise", w.speed.high / cruise(f), 1, 2);
}

// Full throttle no longer means that the motor pulls. The nose must then go down, or it stalls.
void empty_battery_without_tube()
{
  if (verbose)
    std::printf("no tube until the battery is empty\n");
  Flight f(1);
  f.remove_mission(); // no borders
  f.set_wind(2);
  f.set_channels(sticks_after_climb(f));
  f.advance(20);
  f.set_fault(Fault::Airspeed);
  double steepest = 0;
  while (f.phase() == Phase::Flying && f.seconds_flown() < 7200)
  {
    f.advance(0.1);
    if (f.phase() == Phase::Flying)
      steepest = std::max(steepest, std::fabs(roll(f)));
  }
  check("the battery is empty", f.battery_left() < 0.1);
  check("the autopilot knows that", f.autopilot().battery_empty);
  check("lands", f.phase() == Phase::Landed);
  between("largest bank, deg", steepest, 0, 30);
}

// The estimate follows a tube that suddenly reads too low, and takes the difference for wind.
void half_blocked_tube(Airframe airframe, unsigned seed)
{
  if (verbose)
    std::printf("airspeed tube reads 30%% too low, seed %u\n", seed);
  Flight f(seed);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(4);
  f.set_channels(sticks_after_climb(f));
  f.advance(60);
  check("a good tube counts", estimator_sensor_ok(&f.autopilot().estimator, SENSOR_AIRSPEED));
  f.set_fault(Fault::AirspeedLow);
  f.advance(40);
  check("it is noticed", !estimator_sensor_ok(&f.autopilot().estimator, SENSOR_AIRSPEED));
  const Watch w = watch(f, 90);
  check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
  between("lowest height, m", w.height.low, 15, 35);
  check("it stays ignored", !estimator_sensor_ok(&f.autopilot().estimator, SENSOR_AIRSPEED));
}

// After a long blockage the wind is a guess. On a straight line a wrong wind can hide a wrong tube.
void tube_counts_after_a_turn(Airframe airframe, unsigned seed)
{
  if (verbose)
    std::printf("airspeed tube blocked for long, seed %u\n", seed);
  Flight f(seed);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  f.set_wind(2);
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(10);
  f.set_fault(Fault::Airspeed);
  f.advance(30);
  f.set_fault(Fault::None);
  f.advance(20);
  const Estimator& e = f.autopilot().estimator;
  check("not on a straight line", !estimator_sensor_ok(&e, SENSOR_AIRSPEED));
  c[ROLL] = c[YAW] = 0.35;
  f.set_channels(c);
  while (f.autopilot().target.bank < radians(20))
    f.advance(0.02);
  c[ROLL] = c[YAW] = 0;
  f.set_channels(c);
  f.advance(30);
  check("after a turn", estimator_sensor_ok(&e, SENSOR_AIRSPEED));
}

void motor_failure(Airframe airframe)
{
  if (verbose)
    std::printf("disarmed in auto\n");
  Flight f(9);
  f.set_airframe(airframe);
  f.remove_mission(); // no borders
  Channels c = sticks_after_climb(f);
  f.set_channels(c);
  f.advance(10);
  c[ARM] = -1;
  f.set_channels(c);
  const Watch w = watch(f, 15);
  between("glides: lowest speed, share of cruise", w.speed.low / cruise(f), 0.8, 1.1);
  while (f.phase() == Phase::Flying && f.seconds_flown() < 300)
    f.advance(0.1);
  check("  and lands", f.phase() == Phase::Landed);
  f.advance(6);
  check("  and knows that", f.autopilot().status == AUTOPILOT_LANDED);
}

} // namespace

int main(int count, char** arguments)
{
  verbose = count > 1 && std::strcmp(arguments[1], "-v") == 0;
  for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar})
  {
    std::printf("%s\n", airframe == Airframe::Span50 ? "50 cm glider" : "EasyStar 3");
    refuses(airframe);
    for (const double wind : {0.0, 2.0, 4.0})
    {
      for (unsigned seed = 1; seed <= 5; ++seed)
        holds(airframe, wind, seed);
    }
    broken_sensor(airframe, Fault::Gnss, true);
    broken_sensor(airframe, Fault::Airspeed, true);
    broken_sensor(airframe, Fault::Barometer, true);
    broken_sensor(airframe, Fault::Compass, true);
    for (const Fault fault : {Fault::GnssStuck, Fault::AirspeedStuck, Fault::BarometerStuck, Fault::CompassStuck})
    {
      broken_sensor(airframe, fault, true);
    }
    broken_sensor(airframe, Fault::Inertial, false);
    for (unsigned seed = 1; seed <= 5; ++seed)
      downwind_throw(airframe, seed);
    for (unsigned seed = 1; seed <= 3; ++seed)
      rising_air(airframe, seed);
    for (unsigned seed = 1; seed <= 5; ++seed)
      tube_counts_after_a_turn(airframe, seed);
    for (unsigned seed = 1; seed <= 5; ++seed)
      half_blocked_tube(airframe, seed);
    two_broken_sensors(airframe);
    broken_at_start(airframe, Fault::Compass);
    broken_at_start(airframe, Fault::Barometer);
    rescues(airframe, 0.5);
    rescues(airframe, -0.5);
    radio_loss(airframe);
    motor_failure(airframe);
  }
  for (unsigned seed = 1; seed <= 10; ++seed)
    tube_comes_back(seed);
  for (unsigned seed = 1; seed <= 5; ++seed)
  {
    straight_without_tube(4, 0, seed);
    straight_without_tube(2, 3, seed);
  }
  empty_battery_without_tube();
  long_flight();
  std::printf("%d failures\n", failures);
  return failures != 0;
}
