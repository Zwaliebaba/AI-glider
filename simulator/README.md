# Simulator

Fly the [Ranger 600](../Design/small-glider.md) on a Windows PC with your own transmitter. **Only its looks are a Ranger so far:** it still flies like a 50 cm glider of our own design, which has nearly the same speed, until the real one has been measured. The sticks go through the [supervisor software](../supervisor/README.md) that will run on board 1, so arming, radio loss and fallback behave as they will in the air. The auto switch hands control to the [flight software](../flight/README.md) of board 2, which flies on simulated sensors.

![Chase view](picture.png)

## Start

Build as described in the [main README](../README.md), then run `build\simulator\Release\simulator.exe`. Every build on GitHub also has a ready-made program: open the run and download `simulator`.

1. Connect the transmitter by USB and choose joystick mode on its screen. Any EdgeTX transmitter works; without one, the keyboard steers.
2. Move every stick and switch, and check the bars at the top right.
3. With the throttle low, switch channel 5 on to arm the motor (key F1 on the keyboard). After a radio loss, or when the autopilot stops, the motor stays locked until you lower the throttle to zero once. **MOTOR LOCKED** then stands on the screen, with the keys to press. You cannot arm while auto flies: switch auto off first.
4. Press Space to throw the glider into the wind.

With the Ranger 600, **BATTERY EMPTY** means that the supervisor stopped the motor to save power for the servos. Glide down and land. Lowering the throttle to zero once gives [a few more seconds of power](../supervisor/README.md#empty-battery).

| Key | Action |
| --- | --- |
| Space, R | Throw the glider; take it back in the hand, with all sensors working and the motor not armed |
| P | Switch between the Ranger 600 and the EasyStar 3, a larger glider of 1.4 m for comparison |
| V | From your position, or from behind the glider |
| G | Wind: calm, 2, 4 or 6 m/s, always from the north |
| U | Rising air: none, 1 or 2 m/s, over the whole field |
| O | Trees and houses that you can hit, and a camera that sees them |
| C | With the camera: fog on or off |
| Q, E | Before the throw: turn yourself left or right, 45° at a time |
| T | Switch the radio link off and on |
| K | Keyboard instead of the transmitter |
| Arrows, W, S | Keyboard: steer, more and less motor |
| F1 | Keyboard: arm switch, channel 5 |
| F | Keyboard: auto switch, channel 6 |
| M, H | Keyboard: channel 7, fly the route or fly home; press again to stop |
| B | Break one sensor after the other: silent, blocked, or stuck at its last reading |
| L | Show the log of the latest flight in its folder |
| Shift + arrows, N | Keyboard: move the neutral position (trim); clear the trim |

## Transmitter setup

Channels: 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 arm, 6 autopilot, 7 task for a switch with three positions. The flight model behind the Ranger 600 has no ailerons, so there the roll stick moves the rudder, and the ailerons you see stand still. On the EasyStar 3 it moves only the ailerons, as on the real aircraft. If a bar moves the wrong way, reverse that channel in the transmitter: roll right, pitch forward, throttle up and yaw right must all move a bar to the right.

Full rudder ends in a spiral dive within seconds, as the flight model predicts. Start with small movements.

## Autopilot

1. Before the throw, leave the glider in the hand for two seconds.
2. Climb above 10 m and switch channel 6 on, or press F. The panel shows the bank and height it holds.
3. Steer with the sticks: the glider keeps the new bank or height when you let go.
4. Press M to fly the four waypoints, or H to fly home. With a transmitter, use channel 7: up for the route, down for home.
5. Switch auto off to fly by hand again. Set your throttle first.

The map on the right shows the red border of the flight area, the waypoints and the green circle at home; the grey dot is you. The same border, circle and waypoints stand in the field. The [flight software](../flight/README.md) explains what happens at the border.

Switch the radio off with T, or break a sensor with B, to see what the software does. On the real aircraft the autopilot stays disabled until stage 9, so there a lost radio always means fallback.

## Between the trees

Press O for a field with trees and houses, a camera in the nose, and a route at 12 m, below the tree tops. Throw the glider, press F above 10 m and then M: it flies the route and goes around whatever stands in the way. The program says when it does.

Below the map you see what the camera sees: sky, grass, and obstacles in red. The red bars below it show the distance: the longer, the closer. Orange dots on the map are the trees it remembers. Press C for fog: it then climbs to 40 m, where nothing stands in the way.

**The camera picture is drawn, not recognised.** The simulator imitates a trained network, with the mistakes we expect: rough edges, overlooked trees and things that are not there. How far it recognises trees and trunks was [measured with our first network](../Design/first-network.md), on pictures from a car. The mistakes are still guesses.

## Flight log

Every flight is saved as a text file in `Documents\AI Glider logs`, from 20 seconds before the throw until 2 seconds after the landing. Press L to find the latest one. Ten minutes take about 6 MB, and the program never deletes a log.

It has 20 lines per second: sticks and switches, sensor readings, what the software estimated and wanted, and what was really true. The last column, `event`, says why something changed or was refused, for example `arming refused: throttle at 85 % (must be zero)`. Filter on that column in a spreadsheet to follow a flight.

## Trim

With centred sticks a glider keeps its **speed**, not its height: more motor makes it climb, no motor makes it sink. The EasyStar 3 flies level at about 60% motor, and at 65% when the battery is nearly empty. To fly level with more power, trim the nose down: hold Shift + up in short taps. It then flies faster, and 10% of trim is already a lot.

**The EasyStar's motor sits above the wing, so power pushes its nose down.** Give power slowly and pull the nose up a little; when you take power away, the nose rises. The propeller also rolls the glider slowly to the left. Throw it with 60% motor or more, and hold it level.

Taking the glider back with R or P sets the keyboard's throttle to zero and its switches off, but R keeps the trim. A transmitter keeps its real switches: move the arm switch off and on to arm again.

With a transmitter, use its own trim buttons. Changing glider clears the keyboard trim.

## Landing

The screen judges every landing. **Clean:** at most 1.4 m/s of sink, not too fast over the ground, and no wing tip first. **Rough** names the first thing to do better. **Crash** means more than 3 m/s of sink, a very fast or steep touchdown, or more than 45° of bank.

## A crooked glider

No glider is built quite straight. In the tests the wings are twisted by half a degree and the fin is turned by one degree. The test first trims that glider in flight, copies the trimmed servo pulse into the supervisor, and then takes the radio away. Both gliders come down in a gentle turn that way.

**Without that trim the EasyStar 3 does not.** An aileron that is off by 5 µs already gives 23° of bank instead of 17°, 10 µs gives about 31° and a hard landing, 20 µs about 45°. The [supervisor's README](../supervisor/README.md) says how to set the pulses.

## Limits

- The flight model has not been compared with a real flight. The first flights by hand, stage 8, provide that data.
- For the EasyStar 3, only mass, span, wing area and motor current come from the maker. The rest is estimated. That includes how strongly the motor pushes the nose down. Its elevator moves up to 25° here; the [manual of its predecessor](https://www.multiplex-rc.de/userdata/filegallery/original/2718_13261-bedienungsanleitung-easystar-2-1--de-en-fr-it-es.pdf) sets only 5 mm, so the real one reacts less sharply.
- The propeller follows a simple law: thrust grows with the square of its speed. The battery follows a typical discharge curve.
- What counts as a clean or rough landing, or as a crash, is a guess.
- The sensors have typical noise and delays; they are not taken from the data sheets of the [chips on board 2](../Design/board2-flight-vision/README.md) yet.
- The Ranger 600 is drawn 60 cm wide and 52 cm long, but touches the ground as the 50 cm glider it flies like. After a steep or crooked landing its nose or a wing tip can stick into the grass. Its flight logs are still called `50 cm`.
- Wind is the same over the whole glider, so a gust does not tip one wing.
- Rising air covers the whole field. Real thermals are small, so a glider flies out of them.
- If the computer cannot keep up, the flight runs in slow motion. The screen then says so.
- The glider slides to a stop on its belly from where it first touches the ground, and does not bounce or tip over. Without the camera of key O, trees are scenery and cannot be hit.

## Code

- `src/flight.cpp`: one flight without graphics: glider, both computers, wind and ground. Tested by `tests/flight_test.cpp`
- `src/sensors.cpp`: imitates the sensors of board 2, with noise, delays and faults. Tested by `tests/autopilot_test.cpp` and `tests/mission_test.cpp`
- `src/obstacle.cpp`, `src/camera.cpp`: trees and houses, and the imitated camera. Tested by `tests/obstacle_test.cpp`
- `tests/obstacle_study.cpp`: flies hundreds of random woods and counts the hits. Run it after a change to the avoidance: `obstacle_study 100 woods`
- `src/noise.h`: random numbers that are the same with every compiler, so a seed always means the same flight
- `src/pilot_screen.cpp`: what the pilot reads on the transmitter, decoded from the supervisor's live flight data. Tested by `tests/screen_test.cpp`
- `src/recorder.cpp`: writes the flight logs. Tested by `tests/recorder_test.cpp`
- `src/scene.cpp`: shapes and cameras
- `src/ranger.cpp`: the shape and paint of the Ranger 600, fitted to a photograph
- `src/renderer.cpp`, `src/shaders.h`: Direct3D 12
- `src/transmitter.cpp`: USB transmitter and keyboard
- `src/main.cpp`: window, instruments and main loop
