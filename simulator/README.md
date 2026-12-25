# Simulator

Fly a 50 cm glider on a Windows PC with your own transmitter. It stands in for the [Ranger 600](../Design/small-glider.md), which has nearly the same speed, until that one has been measured. The sticks go through the [supervisor software](../supervisor/README.md) that will run on board 1, so arming, radio loss and fallback behave as they will in the air.

![Chase view](picture.png)

## Start

Build as described in the [main README](../README.md), then run `build\simulator\Release\simulator.exe`. Every build on GitHub also has a ready-made program: open the run and download `simulator`.

1. Connect the transmitter by USB and choose joystick mode on its screen. Any EdgeTX transmitter works; without one, the keyboard steers.
2. Move every stick and switch, and check the bars at the top right.
3. With the throttle low, switch channel 5 on to arm the motor (key A on the keyboard). After a radio loss the motor stays off until you lower the throttle once.
4. Press Space to throw the glider into the wind.

| Key | Action |
| --- | --- |
| Space, R | Throw the glider; take it back in the hand |
| P | Switch between the 50 cm glider and the EasyStar 3, the bought test aircraft |
| V | From your position, or from behind the glider |
| G | Wind: calm, 2, 4 or 6 m/s, always from the north |
| T | Switch the radio link off and on |
| K | Keyboard instead of the transmitter |
| Arrows, W, S, A | Keyboard: steer, more and less motor, arm |
| Shift + arrows, N | Keyboard: move the neutral position (trim); clear the trim |

## Transmitter setup

Channels: 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 arm, 6 autopilot. The 50 cm glider has no ailerons, so the simulator adds the roll stick to the rudder. On the EasyStar 3 that stick moves ailerons and rudder together. If a bar moves the wrong way, reverse that channel in the transmitter: roll right, pitch forward, throttle up and yaw right must all move a bar to the right.

Full rudder ends in a spiral dive within seconds, as the flight model predicts. Start with small movements.

## Trim

With centred sticks a glider keeps its **speed**, not its height: more motor makes it climb, no motor makes it sink. The EasyStar 3 model flies level at about 15% motor. To fly level with more power, trim the nose down: hold Shift + up in short taps. It then flies faster, and 10% of trim is already a lot: from 8 to 13 m/s.

With a transmitter, use its own trim buttons. Changing glider clears the keyboard trim.

## Limits

- The flight model has not been compared with a real flight. Stage 3, the flying logger, provides that data.
- For the EasyStar 3, only mass, span, wing area and motor current come from the maker. The rest is estimated. Its high motor pushes the nose down when you add power; the model leaves that out.
- Wind is the same over the whole glider, so a gust does not tip one wing.
- The glider stops where it first touches the ground. Trees are scenery and cannot be hit.

## Code

- `src/flight.cpp`: one flight without graphics: glider, supervisor, wind and ground. Tested by `tests/flight_test.cpp`
- `src/scene.cpp`: shapes and cameras
- `src/renderer.cpp`, `src/shaders.h`: Direct3D 12
- `src/transmitter.cpp`: USB transmitter and keyboard
- `src/main.cpp`: window, instruments and main loop
