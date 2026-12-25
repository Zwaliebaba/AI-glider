# Flight software

Will run on board 2, the flight computer. Until that board exists it flies in the [simulator](../simulator/README.md), with the same C code. It holds bank, height and speed; following waypoints comes later.

- `src/estimator.c`: works out attitude, position, speed and wind from the sensors
- `src/control.c`: **moves the surfaces and the motor. Review this file first**
- `src/autopilot.c`: decides when it may fly, follows the sticks and talks to the supervisor
- `src/log.c`: lists the fields of the flight log. The simulator writes them as text; board 2 will store the same fields
- Tests: [`simulator/tests/autopilot_test.cpp`](../simulator/tests/autopilot_test.cpp) flies both gliders in wind and with broken sensors

## What the auto switch does

- **Switching on** keeps the present bank and height and flies at cruise speed. A nearly level glider becomes level.
- **The sticks still work**, but move the target. Roll changes the bank, up to 30°; pitch makes it climb or descend. When you let go, the glider keeps what it has.
- **Switching off** gives you control at once. The motor then follows your throttle stick.
- **It refuses** below 10 m above the start, or when too many sensors fail. Then you simply keep control. When it is ready again, switch off and on.
- **Height** stays between 10 and 110 m above the start.
- **Heading is not held.** The glider flies straight on or circles, and drifts with the wind. Keep it in sight.

It holds speed with the nose and height with the motor. So if the motor stops, the glider sinks at a safe speed and does not stall.

## When something fails

| Failure | What happens |
| --- | --- |
| Satellite navigation, airspeed, barometer or compass | It flies on with the others |
| Satellite navigation and airspeed, or satellite navigation and barometer | It reports a fault. The supervisor stops the motor and holds a gentle turn until you move a stick |
| Inertial sensor | The same, within 0.1 seconds |
| Radio | It circles down with the motor off. Flying home comes with the waypoints |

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
- A flapping or half-blocked airspeed tube is only noticed when it disagrees strongly with the other sensors.
