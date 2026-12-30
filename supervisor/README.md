# Supervisor software

Runs on [board 1](../Design/board1-supervisor/README.md) and decides who controls the glider. It is small on purpose: every other part of the glider may fail, this one may not.

- `src/crsf.c`: decodes the serial protocol of the radio receiver
- `src/supervisor.c`: **the rules. Review this file first**
- `src/telemetry.c`: sends live flight data to the transmitter. It only reads the state of the rules and cannot change it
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
- **Battery empty,** only on a board that hangs directly on one lithium cell: see [below](#empty-battery). The servos keep following the pilot.
- **The autopilot is disabled** in `SupervisorDefaultConfig()` until stage 9 of the [plan](../Design/glider-design.md). Until then a lost radio always leads to fallback.

**Disarm before you switch the transmitter off.** Once the autopilot is enabled, a lost radio while armed means that the flight computer flies home, with the motor on.

## Empty battery

On board 2 and the small board the motor, the servos and this processor share one lithium cell. The motor therefore stops in time, in every mode, so that the servos keep their power:

| Voltage while flying | What happens |
| --- | --- |
| Below 3.5 V | The red light blinks |
| Below 3.3 V, 3 seconds in total | The motor stops |
| Below 3.0 V, 0.5 seconds in total | The motor stops |

- **Short dips do not stop the motor,** because losing it in a climb is a danger of its own. The time counts back down while the motor runs with enough voltage. A pause without the motor does not count, because then the voltage always rises.
- **A held throttle does not start the motor again.** Lower it to zero: when the voltage is back above 3.3 V you get the motor again, for at most another 3 seconds if the battery really is empty. That is meant for the last metres before landing.
- **A cold battery stops the motor at full throttle although it still holds energy.** Lower the throttle and fly on with less. **So before every throw, hold the glider tight and give full throttle for 4 seconds.** If the motor stops, do not throw.
- **On auto** the flight computer stops the motor first, after 2 seconds below 3.3 V, and glides down. If the supervisor is first, it reports that the motor is not available. While the autopilot flies, a low throttle stick does not give the motor back; take over first.
- **A reading below 2 V counts as a failed measurement.** It does not stop the motor.

**The limits are guesses** until board 2 has measured the dips with the real motor, battery and servos. They are in `SupervisorOneCellConfig()`. In [the simulator](../simulator/README.md) the small glider flies with them.

**Board 1 has no such protection.** It sees only the 5 V of the motor controller, not the battery, so there the motor controller must stop the motor in time.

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

## Live flight data on the transmitter

The supervisor sends flight data back through the receiver, one value every 0.1 seconds. **This has only been tested on a PC, not with a real receiver.**

| Sensor in EdgeTX | Meaning | Source |
| --- | --- | --- |
| RxBt | Voltage of one cell of the flight battery, in steps of 0.1 V | Flight computer |
| Alt | Height above the starting point | Flight computer |
| Airspeed | Speed through the air, not over the ground. Needs ExpressLRS 3.5.5 and EdgeTX 2.11.2 or newer | Flight computer |
| FM | Flight mode, see below | Supervisor; the task comes from the flight computer |

| Flight mode | Meaning |
| --- | --- |
| DISARMED, MANUAL | The pilot flies, with the motor off or available |
| MOTOR LOCKED | The pilot flies. Lower the throttle once to get the motor back |
| BATTERY EMPTY | The supervisor stopped the motor, by hand or on auto. Land now |
| HOLD, ROUTE, HOME, TURN BACK, NO POSITION, DESCEND | What the autopilot does |
| AUTOPILOT | The autopilot flies, but its task is not known |
| FALLBACK | Nobody flies: motor off, gentle turn |
| WAITING | No radio contact since power-up |

- **A value that is not known is not sent,** for example when the flight computer has been silent for 0.5 seconds. EdgeTX then marks the sensor as lost. Board 1 without a flight computer sends only the flight mode.
- **RxBt can show about 5 V.** That is not the flight battery: the ER4 also measures its own supply and uses the same name. Whether it stops doing so once our voltage arrives must be tested.
- **Ignore Curr, Capa and Bat%.** They belong to the same message as the voltage and stay 0, because nothing measures them.
- **Radio lost means no data either.** The last values stay on the screen for a while.

To set it up:

1. Configure output 3 of the receiver as serial RX first, then connect it to J8. Until then both sides could drive the same wire.
2. In the ExpressLRS menu of the transmitter, set the packet rate to 250 Hz and the telemetry ratio to 1:16. According to the [ExpressLRS tables](https://www.expresslrs.org/info/telem-bandwidth/) all four values then arrive about every 0.6 seconds, against more than 4 seconds at 1:64.
3. On the telemetry page of the transmitter, choose *Discover new sensors*.

The message formats follow the [CRSF specification](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md). The flight computer puts its values in channels 7 to 10 of the frame it already sends, so the link carries no extra traffic.

## Lights

| Light | Meaning |
| --- | --- |
| OK, green | Blinks while the software runs |
| PIL, blue | The pilot has control |
| ERR, red | Steady: fallback. Slow blink: waiting for the radio. Fast blink: supply too low, below 4.5 V on board 1 and below 3.5 V on one cell |

## Build and load

Needs the Arm GNU toolchain (`arm-none-eabi-gcc`), CMake and Ninja or Make.

```
cmake -B build-supervisor --toolchain cmake/cortex-m0plus.cmake
cmake --build build-supervisor
```

This makes two programs. **Choose the one for your board:**

| Program | Board |
| --- | --- |
| `supervisor.bin` | Board 1, on 5 V |
| `supervisor_one_cell.bin` | Board 2 and the small board, on one lithium cell. Only this one stops the motor on an empty battery |

With the wrong program on one cell, the red light blinks fast all the time. The first line on the serial port also names the kind of supply.

Load the program from `build-supervisor/` at address `0x08000000` with STM32CubeProgrammer. The programmer's serial port (115200 baud) then shows the mode, supply voltage and outputs five times per second.

**Unplug the motor before you connect a debugger.** While the processor is halted the last pulses keep repeating. The watchdog normally ends that after 0.1 seconds, but many debuggers switch the watchdog off during a halt.

## Set on the bench, per aircraft

The fallback positions in `SupervisorDefaultConfig()` are guesses: 1500 µs is not necessarily your trimmed neutral, and 1511 µs is about 1° only if servo arm and rudder horn are equally long. Trim the glider in flight first, then copy the pulse lengths from the serial output and add the turn. The 1° turn was simulated for the 50 cm glider and for an estimated model of a larger glider, the EasyStar 3.

**Do this before you rely on the fallback.** The ailerons matter most: in the simulation of the EasyStar 3, 10 µs beside the trimmed pulse turned the gentle circle into a bank of about 31° and a hard landing. After setting the pulses, test it: switch the transmitter off well above 50 m over an empty field, with the motor off. Allow for the several seconds a transmitter needs to start and connect again.

Connect the ailerons to S1, the elevator to S2 and the rudder to S3. An aircraft with two aileron servos needs a Y-cable on S1.
