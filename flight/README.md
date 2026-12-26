# Flight software

Will run on board 2, the flight computer. Until that board exists it flies in the [simulator](../simulator/README.md), with the same C code. It holds bank, height and speed, flies a route of waypoints, stays inside an area and flies home.

- `src/estimator.c`: works out attitude, position, speed and wind from the sensors
- `src/control.c`: **moves the surfaces and the motor. Review this file first**
- `src/guidance.c`: finds the bank that follows a line or a circle, and the way back from a border
- `src/autopilot.c`: **decides what to fly: sticks, route, home, or down. Review this second.** Also talks to the supervisor
- `src/log.c`: lists the fields of the flight log. The simulator writes them as text; board 2 will store the same fields
- Tests: [`autopilot_test.cpp`](../simulator/tests/autopilot_test.cpp) and [`mission_test.cpp`](../simulator/tests/mission_test.cpp) fly both gliders in wind and with broken sensors

## What the auto switch does

- **Switching on** keeps the present bank and height and flies at cruise speed. A nearly level glider becomes level.
- **The sticks still work**, but move the target. Roll changes the bank, up to 30°; pitch makes it climb or descend. When you let go, the glider keeps what it has.
- **Switching off** gives you control at once. The motor then follows your throttle stick.
- **It refuses** below 10 m above the start, or when too many sensors fail. Then you simply keep control. When it is ready again, switch off and on.
- **Height** stays between 10 and 110 m above the start.
- **Heading is not held** without a route. The glider flies straight on or circles, and drifts with the wind.

It holds speed with the nose and height with the motor. So if the motor stops, the glider sinks at a safe speed and does not stall.

## Route, area and home

The pilot prepares a **mission** before the flight: up to 16 waypoints, the corners of the area, and home. The software refuses a mission with a waypoint within 50 m of a border, or with heights outside 10 to 110 m.

Channel 7 chooses what auto does:

| Switch | Auto |
| --- | --- |
| Middle, or not set up | Holds bank and height, and follows the sticks |
| Up | Flies the waypoints in order, again and again |
| Down | Flies home and circles there with a radius of 30 m |

- **A stick always wins.** Moving roll or pitch stops the route. Move the switch to continue.
- **The border counts in every auto mode.** The software predicts a left and a right turn with the present wind, and turns back when only 12 m would remain, plus 1.5 m for every m/s of wind. It then tries the same waypoint once more, and skips it if the border turns it back again. It does not limit you when you fly by hand.
- **Home is a point in the field, not the pilot.** The glider also comes down there without a radio, up to about 85 m from it. Keep people away from that circle.

## When something fails

| Failure | What happens |
| --- | --- |
| Satellite navigation, airspeed, barometer or compass is silent, or keeps repeating one reading | It flies on with the others. Without airspeed it flies 15% faster, because it then knows its speed less well. A blocked tube can count again, see below |
| Satellite navigation and airspeed, or satellite navigation and barometer | It reports a fault. The supervisor stops the motor and holds a gentle turn until you move a stick |
| Inertial sensor | The same, within 0.1 seconds |
| Radio | It flies home, circles there for 20 seconds and then circles down with the motor off. The motor stops at the latest after 150 seconds |
| Radio and satellite navigation | It circles down where it is, with the motor off |
| Satellite navigation on a route | It circles at the same height and drifts with the wind until the position returns. **It cannot guard the border meanwhile** |

**An airspeed tube that comes free.** A drop of rain or some grass can block the tube and come loose again. The software uses the tube again after its reading has agreed for 5 seconds with the speed that follows from satellite navigation and the wind, to within 0.8 m/s. After the first 8 seconds without the tube, the wind is only a guess, so the glider must also have turned by 90° during that agreement: on a straight line a wrong wind can hide a wrong tube. **If you hold a straight line, the tube therefore stays ignored until the next turn.** Without satellite navigation it stays ignored too.

**Rising air.** When the motor is off and the glider is still too high, it flies up to 60% faster, because a fast glider sinks more: about 2.3 m/s instead of 0.9. It slows down again near its target height or the ground. Air that rises faster than 2 m/s over a large area can still carry it up. In 1.5 m/s it stayed within about 11 m of the height it wanted.

When the radio returns, the glider keeps flying home, or keeps coming down, until you move a stick or a switch. The motor therefore never starts by itself.

## Sensors

| Sensor | Rate | Used for |
| --- | --- | --- |
| Inertial sensor | 200 Hz | Attitude and speed between the other readings |
| Satellite navigation | 10 Hz, 0.12 s late | Position and speed over the ground |
| Barometer | 50 Hz | Height |
| Airspeed tube | 50 Hz | Speed through the air, and with that the wind |
| Compass | 50 Hz | Heading |

The glider must lie still for two seconds after switching on, with a working compass and barometer. If one of them is silent, it reports a sensor fault and you can only fly by hand. A computer that restarts in flight therefore does not come back by itself; you fly on by hand.

## Limits

- Tuned on estimated flight models, not on a real glider. Expect to adjust the values in `control_50cm_config()` and `control_easystar_config()` after the first flights.
- Sensor noise and delays are typical values. The chips are chosen with board 2.
- The step time on the real processor has not been measured.
- In 200 simulated flights with 4 m/s of wind it stayed at least 3 m inside the border, and at least 2 m in 48 flights with rising air of 1.5 m/s as well. Real gusts can be worse, so place the border with room to spare.
- It does not flare before it lands. After a lost radio in 4 m/s of wind, 5 of 40 simulated landings were hard.
- It does not know the battery level or the height of the ground, and does not see obstacles.
- Flying into strongly rising air can drop a wing. In simulation it briefly rolled up to 67°, and recovered every time.
- In simulation a tube that read 30% too low never counted again with steady wind, also with gusts at 4 m/s. While the wind rose from 2 to 6 m/s just after the blockage, it did in 4 of 32 flights. A tube that reads 20% too low sometimes counts again.
- With a blocked tube and wind that rises from 2 to 6 m/s, the small glider crashed in up to 2 of 16 simulated straight flights: on a straight line it cannot notice the new wind. In a steady turn none crashed.
- A flapping or half-blocked airspeed tube is only noticed when it disagrees strongly with the other sensors.
