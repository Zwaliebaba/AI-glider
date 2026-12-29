// Compares what the pilot reads on the transmitter with the simulated flight.
#include "fly.h"

int main(int _argc, char**)
{
  verbose = _argc > 1;
  std::printf("in the hand\n");
  Flight flight(1);
  Channels sticks{};
  sticks[THROTTLE] = sticks[ARM] = sticks[AUTOPILOT] = -1;
  flight.set_channels(sticks);
  flight.advance(4);
  check("mode", flight.screen().mode == "DISARMED");
  check("everything arrives", flight.screen().battery && flight.screen().height && flight.screen().airspeed);
  between("frames per second", flight.screen().frames / 4.0, 9, 10);

  std::printf("on the autopilot\n");
  Flight held(2);
  sticks = sticks_after_climb(held);
  check("mode while the pilot flies", held.screen().mode == "MANUAL");
  held.set_channels(sticks);
  held.advance(2);
  check("mode", held.screen().mode == "HOLD");
  sticks[TASK] = -1;
  held.set_channels(sticks);
  held.advance(1);
  check("mode after the pilot calls it home", held.screen().mode == "HOME");
  for (int second = 0; second < 30; ++second)
  {
    held.advance(1);
    const PilotScreen& s = held.screen();
    between("battery, V", s.battery.value_or(0) - static_cast<double>(held.autopilot().cell_voltage), -0.11, 0.11);
    between("height, m", s.height.value_or(-1000) - height(held), -4, 4);
    between("airspeed, m/s", s.airspeed.value_or(-1000) / 3.6 - held.airspeed(), -2.5, 2.5);
  }

  std::printf("radio lost\n");
  held.set_radio(false);
  const int before = held.screen().frames;
  held.advance(5);
  check("nothing arrives", held.screen().frames == before);
  held.set_radio(true);
  held.advance(1);
  check("the supervisor kept sending", held.screen().frames > before);

  std::printf("flight computer stops\n");
  Flight failed(3);
  sticks = sticks_after_climb(failed);
  failed.set_channels(sticks);
  failed.advance(5);
  failed.set_fault(Fault::Inertial);
  failed.advance(1.5);
  check("mode", failed.screen().mode == "FALLBACK");
  const PilotScreen atStop = failed.screen();
  failed.advance(2);
  // Only the flight mode still comes. The transmitter reports the other values as lost.
  between("frames in 2 seconds", failed.screen().frames - atStop.frames, 19, 21);
  check("no old height", failed.screen().height == atStop.height);

  std::printf("%d failures\n", failures);
  return failures != 0;
}
