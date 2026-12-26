# Supervisor software

Runs on [board 1](../Design/board1-supervisor/README.md) and decides who controls the glider. It is small on purpose: every other part of the glider may fail, this one may not.

- `src/crsf.c`: decodes the serial protocol of the radio receiver
- `src/supervisor.c`: **the rules. Review this file first**
- `target/`: start-up code and drivers for the STM32G0B1; the only part that needs the board
- `tests/`: the rules checked on the PC, including random failures

## Who flies

| Mode | When | Motor | Servos |
| --- | --- | --- | --- |
| Waiting | No radio contact since power-up | Off | Fixed gentle turn |
| Pilot | Radio works | Pilot, if armed | Pilot |
| Autopilot | The pilot switches it on, or the radio is lost while the flight computer works | Flight computer, if armed | Flight computer |
| Fallback | Nobody can fly | Off | Fixed gentle turn |

- **Arming.** Move the arm switch from off to on with the throttle low. After a restart in flight the motor stays off until you do this again; the servos work at once. You cannot arm while the flight computer flies.
- **After a fallback** the servos follow the pilot as soon as contact returns, but the motor stays off until you lower the throttle once. So a returning radio never starts the propeller by itself. The same holds when the autopilot flew without a radio, because the glider may have landed meanwhile. Gaps shorter than 0.5 seconds do not count.
- **Radio lost** means 0.5 seconds without valid data, or a receiver that reports zero link quality. After such a report only a better one restores contact. Contact counts again after 0.2 seconds of uninterrupted data.
- **Flight computer stopped** means 0.1 seconds without a new frame, a repeated frame, or at once when it reports that it is not ready. It does not get control back by itself. Take over by moving a stick or switching the autopilot off.
- **The autopilot is disabled** in `supervisor_default_config()` until stage 9 of the [plan](../Design/glider-design.md). Until then a lost radio always leads to fallback.

**Disarm before you switch the transmitter off.** Once the autopilot is enabled, a lost radio while armed means that the flight computer flies home, with the motor on.

## Transmitter channels

| Channel | Use | Output |
| --- | --- | --- |
| 1 | Roll | S1 |
| 2 | Pitch | S2 |
| 3 | Throttle | MOT |
| 4 | Yaw | S3 |
| 5 | Arm switch | |
| 6 | Autopilot switch | |
| 7 | Task of the autopilot: route, hold or home | S4, keep it empty |
| 8 | Free, for example a second aileron | S5 |

## Lights

| Light | Meaning |
| --- | --- |
| OK, green | Blinks while the software runs |
| PIL, blue | The pilot has control |
| ERR, red | Steady: fallback. Slow blink: waiting for the radio. Fast blink: 5 V supply below 4.5 V |

## Build and load

Needs the Arm GNU toolchain (`arm-none-eabi-gcc`), CMake and Ninja or Make.

```
cmake -B build-supervisor --toolchain cmake/cortex-m0plus.cmake
cmake --build build-supervisor
```

Load `build-supervisor/supervisor.bin` at address `0x08000000` with STM32CubeProgrammer. The programmer's serial port (115200 baud) then shows the mode, supply voltage and outputs five times per second.

**Unplug the motor before you connect a debugger.** While the processor is halted the last pulses keep repeating. The watchdog normally ends that after 0.1 seconds, but many debuggers switch the watchdog off during a halt.

## Set on the bench, per aircraft

The fallback positions in `supervisor_default_config()` are guesses: 1500 µs is not necessarily your trimmed neutral, and 1511 µs is about 1° only if servo arm and rudder horn are equally long. Trim the glider in flight first, then copy the pulse lengths from the serial output and add the turn. The 1° turn was simulated for the 50 cm glider and for an estimated model of a larger glider, the EasyStar 3.

**Do this before you rely on the fallback.** The ailerons matter most: in the simulation of the EasyStar 3, 10 µs beside the trimmed pulse turned the gentle circle into a bank of about 31° and a hard landing. After setting the pulses, test it: switch the transmitter off well above 50 m over an empty field, with the motor off. Allow for the several seconds a transmitter needs to start and connect again.

Connect the ailerons to S1, the elevator to S2 and the rudder to S3. An aircraft with two aileron servos needs a Y-cable on S1.
