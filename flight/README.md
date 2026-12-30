# Flight software

Will run on board 2, the flight computer. Until that board exists it flies in the [simulator](../simulator/README.md), with the same C code. It holds bank, height and speed, flies a route of waypoints, stays inside an area and flies home. With a camera it also goes around trees and houses.

- `src/estimator.c`: works out attitude, position, speed and wind from the sensors
- `src/control.c`: **moves the surfaces and the motor. Review this file first**
- `src/guidance.c`: finds the bank that follows a line or a circle, and the way back from a border
- `src/autopilot.c`: **decides what to fly: sticks, route, home, or down. Review this second.** Also talks to the supervisor
- `src/obstacles.c`: **remembers where obstacles stand and chooses a way around them. Review this third**
- [`../vision/src/scan.c`](../vision/src/scan.c): turns the marked camera picture into distances. Runs on the vision chip
- `src/log.c`: lists the fields of the flight log. The simulator writes them as text; board 2 will store the same fields
- Tests: [`autopilot_test.cpp`](../simulator/tests/autopilot_test.cpp) and [`mission_test.cpp`](../simulator/tests/mission_test.cpp) fly both gliders in wind and with broken sensors. [`obstacle_test.cpp`](../simulator/tests/obstacle_test.cpp) flies between trees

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

## Around obstacles

Without a camera nothing changes. With one, auto looks 7 seconds ahead, 20 times per second:

1. **The vision chip measures.** The height is known, so the lower the foot of a tree is in the picture, the closer it stands.
2. **The flight computer remembers.** A turn takes a tree out of the picture within a second. The trees therefore go on a map of 144 × 144 m that moves along with the glider.
3. **It tries paths on that map.** If the wanted path is free, it flies that. Otherwise it compares turns of up to 180° to both sides, and takes the one with the most room that leads back to the route.

Trying all 51 paths takes longer than one step of 5 ms may last. So the search is spread over five steps, on its own copy of the map, while the glider keeps steering. **The answer therefore comes 20 ms after the search began.** Until then it flies on with the previous answer. If the wanted path is free, the answer is there at once.

- **It banks only 17° while the way is free,** because a steeper turn leads into a part that the camera has not shown yet. To get out of the way of a tree it still banks 30°.
- **It turns, but never climbs over an obstacle.** That would take too long.
- **A tree counts for more than the border.** To miss a tree it may leave the area by some metres.
- **The camera sees nothing for one second,** for example in fog: the glider climbs in a circle to 40 m and stays above that until the picture returns.
- **It also overrules the sticks** while auto is on. Switch auto off to fly by hand.

What it hits and misses is in [avoiding obstacles](../Design/obstacle-avoidance.md#what-the-simulator-shows).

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

**Without the airspeed tube on a straight line** the software cannot notice that the wind changes. So it can fly much faster or slower than it thinks: in simulation between 0.56 and 1.85 times cruise speed. Three things keep it in the air:

- **The nose stays between two limits that depend on the throttle.** At full throttle it does not go below level, because both gliders then climb and are far from the stall. With the motor idle it stays 6° to 10° down (the small glider 8° to 10°), which is a safe glide.
- **If the glider keeps sinking at full throttle, the motor gives no power**, for example because the propeller broke. The nose may then go down to 10° to glide.
- **The nose and the motor predict the airspeed**, to within 0.4 m/s in both flight models. That prediction slowly corrects the estimate.

**An airspeed tube that reads wrong.** When the tube differs from the predicted airspeed by more than 20% for some seconds, the software ignores it, as if it were blocked. It checks this only from about half throttle up. If the glider sinks at full throttle it checks only when the nose is more than 10° down, because without power the prediction is wrong and the tube right.

**Battery.** When the cell stays below 3.3 V for 2 seconds while the motor pulls, auto stops the motor and glides down. The motor then stays off in auto until the next start, because the voltage rises again without a load. By hand the [supervisor](../supervisor/README.md#empty-battery) stops it, after 3 seconds, and there you can get it back. **Auto also remembers low voltage from the time you flew by hand:** after 2 seconds of it, auto has no motor for the rest of that flight, so it cannot fly home either.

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
| Battery voltage, per cell | 50 Hz | Power of the motor, and stopping it in time. Arrives at pin PA3 of the flight processor |

The glider must lie still for two seconds after switching on, with a working compass and barometer. If one of them is silent, it reports a sensor fault and you can only fly by hand. A computer that restarts in flight therefore does not come back by itself; you fly on by hand.

## Limits

- Tuned on estimated flight models, not on a real glider. Expect to adjust the values in `Control50cmConfig()` and `ControlEasystarConfig()` after the first flights.
- Sensor noise and delays are typical values. They are not taken from the data sheets of the [chips on board 2](../Design/board2-flight-vision/README.md) yet.
- The step time on the real processor has not been measured. Counted in an emulator, in 16 situations between trees, the longest step takes 0.56 million instructions. Work on a new camera picture adds 0.56 million and a satellite fix 0.03 million. At 480 MHz and one instruction per clock cycle that is 2.4 of the 5 ms, if all three come together. When it is measured, `DetourPathsPerStep` in `obstacles.h` sets how much of the search one step does.
- In 200 simulated flights with 4 m/s of wind it stayed at least 3 m inside the border, and at least 2 m in 48 flights with rising air of 1.5 m/s as well. Real gusts can be worse, so place the border with room to spare.
- It does not flare before it lands. After a lost radio in 4 m/s of wind, 5 of 40 simulated landings were hard.
- It does not know the height of the ground. It takes the ground as flat, also to measure how far away a tree is.
- It does not fly home when the battery gets low; it only stops the motor when it is empty. The limit of 3.3 V is a guess until the voltage dip is measured on board 2. A cold battery dips further, so the motor may then stop too early.
- The predicted airspeed comes from the estimated flight models. The values in `control.c` must be measured in the first flights. In simulation it still worked for gliders with 20% more or less thrust, 15% more or less propeller pitch, 20% more or 15% less mass, or twice the body drag.
- Without a camera it does not see obstacles. With one, thin trunks, branches, wires and masts remain invisible.
- Flying into strongly rising air can drop a wing. In simulation it briefly rolled up to 67°, and recovered every time.
- In simulation a tube that stayed 30% too low after a blockage never counted again in 72 flights, circling or on a route. A tube that reads 20% too low did in 10 of 96.
- With a blocked tube the small glider flew straight on for 150 seconds without a crash in 648 simulated flights at 2 to 4 m/s of wind, and in 72 flights while the wind rose from 2 to 6 m/s. In rising wind 13 of those flights were briefly slower than 75% of cruise speed, close to the stall, and lost up to about 10 m of height.
- With a blocked tube and a battery that ran empty in 4 m/s of wind, none of 72 simulated flights of the small glider crashed. If the power disappears at once, for example because the propeller breaks, 2 of 72 stalled and crashed. With a working tube none did.
- A flapping airspeed tube is only noticed when it disagrees strongly with the other sensors. A tube that suddenly read 30% too low was noticed in all 240 simulated straight or circling flights of the small glider, and none crashed. At 20% too low it was noticed in 47 of 72, and at 15% never; none of these crashed either.
