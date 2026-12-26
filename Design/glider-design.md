# Micro glider version 1 design

25 December 2026 · Stefan

This project is about building the electronics and software ourselves; the finished glider is the reward, not the measure. Each stage therefore ends with something new that flies or runs, starting with a control board of our own design in a bought glider.

The final aircraft is a bought Volantex Ranger 600, stripped to its foam and fitted with our own computer, onboard vision and an independent manual override: 60 cm span and about 85 g. It cruises at about 6 m/s for an estimated 41 to 64 minutes in calm air with vision running. Stefan chose this on 25 December 2026 over an airframe of our own design. The [aircraft design](small-glider.md) has the details.

## Requirements

- Flies outdoors in the Netherlands, in the EU open category.
- Follows waypoints and uses onboard vision.
- Hand launch and manual landing; neither is automated.
- Runs our own flight software on our own circuit boards; no standard boards on the aircraft.
- The small glider stays below 250 g and 19 m/s. The test aircraft may be heavier.
- Electronics and software are our own work; the airframes are bought, and the fabrication and assembly of our circuit boards are contracted.

## Airframe

Ailerons, elevator and rudder steer it, as on the test aircraft, so the control software carries over. The foam shell saves us designing and contracting a wing, tail and pod.

| Item | Choice |
| --- | --- |
| Span | 600 mm; wing area not published, about 5.4 dm² |
| Shell | Foam wing, tail and pod of the Ranger 600 |
| Propulsion | One brushless motor behind the pod, 65 mm propeller, matched to a single cell |
| Battery | One 1100 mAh lithium-polymer cell, 22 g |
| Speed | Stall about 5 m/s, cruise about 6.4 m/s |
| Glide ratio | 7 to 11 |
| Turn radius at 30° bank | about 7 m |

The target mass is 85 g, of which 6 g is reserve. The [aircraft design](small-glider.md) lists every part. All values are estimates until we have weighed and measured the shell.

Wind sets the operating limit. Fly it only below about 3 m/s, which leaves 3 m/s of ground speed for the way home. That rules out many days in the Netherlands; the heavier test aircraft and the simulator fill those.

## Electronics

Three processors split the work so that a crash in the flight or vision software never removes manual control.

![The pilot can always override the flight software](electronics.png)

| Function | Proposed part | Why |
| --- | --- | --- |
| Flight computer | STM32H743 | Ample speed and memory for experiments; code starts in the simulator before our board exists |
| Vision computer | STM32N6 | Built-in AI accelerator; a [published test](https://derekmolloy.ie/the-openmv-n6-a-micropython-camera-with-a-real-npu/) of this chip reports 0.75 W and about 27 frames per second |
| Camera | One, facing forward, about 0.6 megapixel with a global shutter | No image skew while the aircraft moves |
| Position | [u-blox MAX-M10S](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf) | 25 mW tracking, 0.5 g, up to 10 Hz by default |
| Airspeed | [Sensirion SDP31](https://www.allaboutcircuits.com/news/sensirion-sdp3x-differential-pressure-sensor-vtol-functionality-drones/) | ±500 Pa range; cruise produces only about 30 Pa, so sensitivity matters |
| Battery | 1100 mAh lithium polymer, one high-voltage cell | About 3.7 Wh, 22 g |
| Supervisor | Small STM32, own regulator | Little code, tested exhaustively, rarely changed |

The inertial sensor, compass and barometer are chosen in the [design of board 2](board2-flight-vision/README.md). The small board then uses the same chips, only the vision chip in a smaller package.

### Our circuit boards

Two roomy boards come first and fly in the bought EasyStar 3. They are too large and heavy for the Ranger 600, which gets one small board with all three processors. Board 1 was ordered at JLCPCB on 25 December 2026. On 26 December Stefan combined the flight and vision computers on board 2, which saves a production round. Its two halves have separate power, so that a fault in the vision half does not delay flying.

| Board | What it teaches | Difficulty |
| --- | --- | --- |
| 1. Supervisor | Power supply, radio input, servo and motor output | Low: two layers, delivered fully assembled |
| 2. [Flight and vision](board2-flight-vision/README.md) | Sensors, logging and GNSS; camera link, external memory and fast signals | High: six layers, parts on both sides, delivered fully assembled; expect a second version |
| 3. Small board | Supervisor, flight and vision on 35 × 22 mm, running from one lithium cell | High: six layers, parts on both sides, contacts hidden under the chips; needed for the Ranger 600 |

Every board follows our [board rules](board-rules.md). The first one: the print and the order files show the direction of every part that can be turned the wrong way.

### What we build and what we buy

| Build | Buy |
| --- | --- |
| All circuit boards, schematic and layout | Radio transmitter, receiver and telemetry radio |
| Sensor drivers and logging | Motor controller, at first |
| State estimation, control, guidance, mission | GNSS module and sensor chips |
| Simulator and ground station | Chip start-up code and compiler tools |
| Vision pipeline and model training | Neural network runtime |

Claude writes the flight software and designs the circuit boards. Stefan reviews both, orders the boards, flashes and flies.

### Bench tools

These stay on the desk and never fly. A known-good board shows whether a fault is in our code or in our hardware, but it does not test our sensors, power supply or layout.

| Tool | Purpose | Needed for |
| --- | --- | --- |
| [STLINK-V3MINIE](https://www.st.com/en/development-tools/stlink-v3minie.html) | Loads and debugs software on our boards; its cable fits the plug on board 1 | Board 1 |
| [NUCLEO-G0B1RE](https://estore.st.com/en/nucleo-g0b1re-cpn.html), optional | Same processor family as the supervisor | Board 1 |
| [NUCLEO-N657X0-Q](https://estore.st.com/en/nucleo-n657x0-q-cpn.html), approved 26 December | Vision software before board 2 exists | Now |
| [STEVAL-CAM-M0I1](https://estore.st.com/en/steval-cam-m0i1-cpn.html), $39, with flat cable | Connects the camera module to that Nucleo | Now |
| [NUCLEO-H753ZI](https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-H743ZI2/10130892) | Reference for the flight computer; replaces the discontinued NUCLEO-H743ZI2. Its STM32H753 is an STM32H743 with added encryption | Board 2 |

### Simulated sensors on the bench

The flight software can be tested against simulated sensors in three steps. Each adds to the previous one, so the boards bought now stay useful.

| Step | How it works | What it tests | Extra hardware |
| --- | --- | --- | --- |
| 1. On the PC | Flight software and simulator run together | Control and mission logic | None |
| 2. On the real processor | The PC sends simulated sensor values over USB and receives servo commands back | Timing, memory use and processor-specific faults | NUCLEO-H753ZI |
| 3. On the real wiring | A second board imitates the sensor chips electrically | Sensor drivers and faults such as a silent sensor | A second Nucleo |

Step 3 has a limit: a microcontroller cannot reliably imitate the fast inertial sensor at full bus speed. That driver is tested at reduced speed and with the real sensor.

Two design rules keep this possible: all sensor access goes through one interface, and board 2 gets a test plug for simulated data.

## Flight software

Everything that can run on a board is written in C, and the PC simulation compiles those same files as C. PC-only tools, such as the 3D view, sensor models and ground station, may use C++. The existing flight model stays in C. The flight code uses no dynamic memory, and the same source also runs in the desktop simulator, because hardware access sits behind one thin interface. Every change is built with warnings as errors and checked by static analysis.

| Module | Job | Rate |
| --- | --- | --- |
| Attitude control | Bank and pitch from ailerons, rudder and elevator | 200 Hz |
| State estimation | Fuse inertial, GNSS, pressure and airspeed data; estimate wind | 200 Hz |
| Energy control | Trade throttle and pitch to hold height and airspeed | 50 Hz |
| Guidance | Follow waypoints, circle, return home | 10 Hz |
| Mission | Modes, geofence, height limit, battery reserve | 10 Hz |
| Vision interface | Accept or reject requests from the vision computer | On message |

Vision has one first job: [avoiding obstacles](obstacle-avoidance.md) such as trees and buildings. It reports which directions are blocked and may ask for a turn. The flight computer checks each request against the geofence, height, airspeed and battery limits before acting.

Failure behaviour:

- Flight computer stops: the supervisor cuts the motor and holds about 1° of rudder until the pilot takes over. In simulation, 4° ends in a spiral dive. The servo positions for this must come from the trimmed aircraft: ailerons only half a degree off already make the EasyStar 3 land hard.
- Pilot radio lost: the supervisor keeps the flight computer in control, which returns home, circles there for 20 seconds and circles down with the motor off. The motor runs at most 150 seconds without a radio. Without a satellite position it circles down on the spot. In stages 1 to 4, before it may steer, the supervisor instead cuts the motor and holds the 1° turn. When the radio returns, the pilot steers at once, but the motor stays off until the throttle has been lowered once.
- Rising air: when the motor is off and the glider still climbs, it flies up to 60% faster, which more than doubles its sink.
- A sensor that keeps repeating one reading counts as silent.
- GNSS lost: hold a gentle circle and alert the pilot, because the circle now drifts with the wind.
- Vision lost, or the camera cannot see: climb to a height without obstacles and continue the waypoint mission.

## Rules in the Netherlands

The design fits the open category as an automatic aircraft that a pilot supervises, not as a fully autonomous one.

- Self-built aircraft must weigh under 250 g and fly slower than 19 m/s to use the lightest rules ([EASA](https://www.easa.europa.eu/en/document-library/easy-access-rules/online-publications/easy-access-rules-unmanned-aircraft-systems?page=5)).
- The test aircraft weighs more than 250 g. Its pilot needs the [A1/A3 certificate](https://www.rdw.nl/drone/vliegbewijs-aanvragen), from an online exam, and must stay [150 m away](https://www.easa.europa.eu/en/node/119320) from uninvolved people and built-up areas. The operator must be registered.
- Autonomous operations are not allowed in the open category. The pilot must keep the aircraft in sight and be able to take control.
- The camera makes operator registration mandatory, even under 250 g. It costs €23 at the [RDW](https://www.rdw.nl/drone/exploitantnummer-aanvragen).
- The height limit is [120 m](https://business.gov.nl/regulation/drones/), and 30 m under low-flying routes.
- Many areas are closed, including some Natura 2000 sites. Check the [GoDrone map](https://www.government.nl/themes/transport/aviation/question-and-answer/aviation/where-can-i-fly-a-drone) before choosing a field.

Sight, not battery, limits range. A 60 cm aircraft is probably hard to judge beyond about 150 m, so endurance means many laps rather than long distance.

## Build and test stages

Every stage has its own result, so stopping after any of them still leaves something finished. Stages 1 to 7 use a bought Multiplex EasyStar 3: 1.37 m span, 700 g, with ailerons and the motor behind the wing. Foam gliders under 250 g were rejected, because they have little room for our boards and owners report that wind bothers them.

**Before stage 1: learn to fly.** Stefan has never flown radio control. Practise on a simulator with the real transmitter, then fly the EasyStar 3 with only the bought receiver and none of our electronics. A fault in our board and a beginner's mistake then never look the same. Done when: ten launches, circuits and landings by hand without damage.

1. **First flight on our own board.** Build the supervisor and fly the glider manually through it. Done when: ten flights without a control fault.
2. **Simulator.** Write the flight model and a 3D view on the PC. Done when: the simulated glider can be flown by hand with the real transmitter.
3. **Flying logger.** Add board 2 as a passenger that only records, with its vision half switched off. Done when: our state estimate matches the logged flight, replayed on the PC.
4. **Simulated sensors.** Run the flight software on the bench board while the PC supplies simulated sensor values. Done when: 100 simulated flights, including sensor failures and radio loss, run in real time without a missed control step.
5. **Stabilised flight.** Let the flight computer hold bank, height and airspeed. Done when: it holds a circle hands-off, and manual control works with the flight computer halted.
6. **Waypoints.** Add guidance, geofence and return home. Done when: ten flights in a row need no pilot correction, after 100 clean simulated missions with wind and faults.
7. **Vision.** Record images, then detect obstacles on the ground, then on board as a passenger, then turn away from virtual trees at 60 m height, and last from a real row of trees. Done when: it turns away in 20 out of 20 approaches, with at most one false alarm in 30 minutes.
8. **Small board.** Put the proven circuits on one board of 35 × 22 mm. Done when: it passes the same bench tests as boards 1 and 2 and weighs at most 5 g.
9. **Ranger 600.** Strip it, fit our board, motor and battery, fly it by hand first and then repeat stages 5 and 6 with its own control settings. Done when: it flies a waypoint mission with vision on, and the measured glide ratio is at least 7.

Stage 2 can run while the first board is being made. The [software](../flight/README.md) for stages 3, 5 and 6 already flies in the simulator: state estimation, holding bank, height and speed, and flying waypoints inside an area. All three stages still need their real flights.

## Contractors

| Work package | Supplier type | What we deliver |
| --- | --- | --- |
| Circuit board fabrication and full assembly | Board maker with parts sourcing | Schematic, layout, parts list, test procedure |
| Motor mount and brackets | Nylon 3D printing service | 3D model with wall thickness and mass limit |
| Assembly and trimming | Experienced model aircraft builder | Drawing of the conversion, balance point, mass targets |

Assembly is the package most likely to be forgotten. Converting, balancing and trimming decide whether the small glider flies, and no parts supplier does them.

## Main risks

- **Losing momentum is the largest risk.** Long stretches without a flight end hobby projects, so the first flight comes before the difficult boards.
- **Our own code will crash an aircraft.** The simulator, the bought glider and the separate override keep that cheap.
- **Board 2 holds two computers.** The first flight with our flight computer now waits until the vision half is drawn too, and every new version renews both halves.
- **Contracting makes iteration slow.** Order at least five boards per round and keep a spare shell.
- **The Ranger 600 needs everything to fit.** The space inside is unknown, the small board cannot be measured or repaired by hand, only 6 g is spare, and no suitable motor has been found yet. If it does not work out, the software and the first two boards still fly in the bought aircraft.
- **Thin obstacles stay invisible.** At 30 m a tree is 61 pixels wide for the network, but a branch or a power line is less than half a pixel. Flying above obstacles, forbidden zones on the map and the pilot remain the real protection.
- **Endurance is an estimate.** It covers level flight in calm air, without climbs. Drag and propeller efficiency are unmeasured.

## Open decisions

- [ ] Which field will be used, and who holds the manual control during tests?

The calculations are in the [sizing script](../sizing/sizing.py). Board drawings are in the subfolders here.
