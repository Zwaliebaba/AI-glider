// Flies the small glider by hand until its battery is empty. The board and the motor hang on the same cell.
#include "fly.h"

namespace
{

Channels armed_in_hand(Flight& flight)
{
  Channels c{};
  c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
  flight.set_channels(c);
  flight.advance(3);
  c[ARM] = 1;
  flight.set_channels(c);
  flight.advance(0.1);
  return c;
}

// Holds the wings level and the nose at an angle, as a pilot does.
void steer(Flight& flight, Channels& c, double nose, double seconds)
{
  for (double t = 0; t < seconds && flight.phase() == Phase::Flying; t += 0.02)
  {
    const AircraftState& s = flight.aircraft().state;
    c[YAW] = Clamp(-0.8 * QuatRoll(s.attitude), -0.4, 0.4);
    c[PITCH] = Clamp(QuatPitch(s.attitude) - nose + 0.1 * s.rates.y, -0.5, 0.5);
    flight.set_channels(c);
    flight.advance(0.02);
  }
}

// Worst case: the motor stops while the nose points up, and the pilot needs a second to notice.
void empties_in_a_climb(unsigned seed)
{
  std::printf("battery runs empty in a climb, seed %u\n", seed);
  Flight f(seed);
  f.set_wind(2);
  Channels c = armed_in_hand(f);
  f.set_battery(0.06);
  f.launch();
  c[THROTTLE] = 1;
  while (f.phase() == Phase::Flying && !f.supervisor().batteryEmpty && f.seconds_flown() < 300)
    steer(f, c, 0.2, 0.1);
  check("the supervisor stops the motor", f.supervisor().batteryEmpty && f.controls().throttle == 0);
  check("before nothing is left", f.battery_left() > 0.005);
  between("height, m", f.height(), 20, 400);
  f.advance(0.1);
  check("the autopilot knows that it has no motor", !f.autopilot().motorAvailable);
  steer(f, c, 0.2, 1);
  double slowest = 100;
  for (int i = 0; i < 50; ++i)
  {
    steer(f, c, -0.1, 0.1);
    slowest = std::min(slowest, f.airspeed());
  }
  between("slowest, m/s", slowest, 3.5, 7);
  check("the transmitter shows it", f.screen().mode == "BATTERY EMPTY");
  while (f.phase() == Phase::Flying && f.seconds_flown() < 1200)
    steer(f, c, -0.1, 0.1);
  check("the motor stays off under a held stick", f.controls().throttle == 0);
  check("lands", f.phase() == Phase::Landed);
}

// A cold cell with energy left. Full power pulls it down, and less power still flies.
void cold_battery()
{
  std::printf("cold battery\n");
  Flight f(4);
  Channels c = armed_in_hand(f);
  f.set_battery(0.4, 0.55);
  f.launch();
  c[THROTTLE] = 1;
  while (f.phase() == Phase::Flying && !f.supervisor().batteryEmpty && f.seconds_flown() < 10)
    steer(f, c, 0.2, 0.1);
  check("full power stops", f.supervisor().batteryEmpty);
  steer(f, c, 0, 1); // the pilot notices
  c[THROTTLE] = -1;
  steer(f, c, -0.1, 0.3);
  const double low = f.height();
  between("height when the motor comes back, m", low, 2, 20);
  c[THROTTLE] = 0.6;
  steer(f, c, 0.1, 30);
  check("less power keeps flying", f.phase() == Phase::Flying && f.controls().throttle > 0.75);
  between("climbs, m", f.height() - low, 3, 200);
}

void warm_battery()
{
  std::printf("warm battery, full throttle down to 15%%\n");
  Flight f(5);
  Channels c = armed_in_hand(f);
  f.launch();
  c[THROTTLE] = 1;
  bool stopped = false;
  while (f.phase() == Phase::Flying && f.battery_left() > 0.15)
  {
    steer(f, c, 0.2, 0.5);
    stopped |= f.supervisor().batteryEmpty;
  }
  check("the motor never stops", !stopped && f.phase() == Phase::Flying);
}

} // namespace

int main(int argc, char**)
{
  verbose = argc > 1;
  for (unsigned seed = 1; seed <= 8; ++seed)
    empties_in_a_climb(seed);
  cold_battery();
  warm_battery();
  std::printf("%d failures\n", failures);
  return failures != 0;
}
