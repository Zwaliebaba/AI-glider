# Micro glider version 1 design

25 December 2026 · Stefan

This project is about building the electronics and software ourselves; the finished glider is the reward, not the measure. Each stage therefore ends with something new that flies or runs, starting with a control board of our own design in a bought glider.

The target aircraft is a 50 cm, 81 g powered glider with our own computer, onboard vision and an independent manual override. It cruises at about 6 m/s for an estimated 44 to 66 minutes in calm air with vision running. Stefan chose this size on 25 December 2026 over an 80 cm version, which would fly about twice as long. The [aircraft design](glider-50cm.md) has the details and the comparison.

## Requirements

- Flies outdoors in the Netherlands, in the EU open category.
- Follows waypoints and uses onboard vision.
- Hand launch and manual landing; neither is automated.
- Runs our own flight software on our own circuit boards; no standard boards on the aircraft.
- The 50 cm glider stays below 250 g and 19 m/s. The test aircraft may be heavier.
- Electronics and software are our own work; airframe parts and the fabrication and assembly of our circuit boards are contracted.

## Airframe

The wing has upturned tips and no ailerons; rudder and elevator steer. The airframe should then tend to level itself if the flight software resets, and it needs only two servos. The price is slower roll response in gusts.

| Item | Choice |
| --- | --- |
| Span and mean chord | 500 mm × 110 mm, 5.5 dm² |
| Wing | CNC-cut foam core, carbon spar, glass or film skin |
| Fuselage | Printed nylon pod, 34 mm wide, on a carbon tube boom |
| Propulsion | One brushless motor, folding propeller, matched to a single cell |
| Battery | One 1100 mAh lithium-polymer cell, 22 g |
| Speed | Stall about 5 m/s, cruise about 6.2 m/s |
| Glide ratio | 7 to 9 |
| Turn radius at 30° bank | about 7 m |

The target mass is 81 g, of which 7 g is contingency. The [mass table](glider-50cm.md#mass) lists every part. All masses are estimates until parts are weighed.

Wind sets the operating limit. Fly it only below about 3 m/s, which leaves 3 m/s of ground speed for the way home. That rules out many days in the Netherlands; the heavier test aircraft and the simulator fill those.

## Electronics

Three processors split the work so that a crash in the flight or vision software never removes manual control.

![The pilot can always override the flight software](electronics.png)

| Function | Proposed part | Why |
| --- | --- | --- |
| Flight computer | STM32H743 | Ample speed and memory for experiments; code starts in the simulator before our board exists |
| Vision computer | STM32N6 | Built-in AI accelerator; a [published test](https://derekmolloy.ie/the-openmv-n6-a-micropython-camera-with-a-real-npu/) of this chip reports 0.75 W and about 27 frames per second |
| Camera | 1 megapixel global shutter | No image skew while the aircraft moves |
| Position | [u-blox MAX-M10S](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf) | 25 mW tracking, 0.5 g, up to 10 Hz by default |
| Airspeed | [Sensirion SDP31](https://www.allaboutcircuits.com/news/sensirion-sdp3x-differential-pressure-sensor-vtol-functionality-drones/) | ±500 Pa range; cruise produces only about 30 Pa, so sensitivity matters |
| Battery | 1100 mAh lithium polymer, one high-voltage cell | About 3.7 Wh, 22 g |
| Supervisor | Small STM32, own regulator | Little code, tested exhaustively, rarely changed |

The inertial sensor, compass and barometer are chosen during the design of board 2. The compact boards then use the same chips, so that only their layout is new.

### Our circuit boards

Three separate boards come first and fly in the bought EasyStar 3. They are too large and heavy for the 50 cm glider, which gets two compact boards joined by a cable: one computer and a separate supervisor. Each of the first three is small enough to finish, test and redo without holding up the others. Board 1 was ordered at JLCPCB on 25 December 2026.

| Board | What it teaches | Difficulty |
| --- | --- | --- |
| 1. Supervisor | Power supply, radio input, servo and motor output | Low: two layers, delivered fully assembled |
| 2. Flight computer | Sensor buses, clean power, logging, GNSS placement | Medium: four layers, delivered fully assembled |
| 3. Vision computer | Camera interface, external memory, fast signals | High: designed last, after boards 1 and 2 work; expect more than one revision |
| 4. Compact supervisor | Running from one lithium cell, 22 × 24 mm | Medium: four layers, parts on both sides |
| 5. Compact computer | Flight and vision on 44 × 24 mm | High: six layers, contacts hidden under the chips; needed for the 50 cm glider |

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
| Attitude control | Bank and pitch from rudder and elevator | 200 Hz |
| State estimation | Fuse inertial, GNSS, pressure and airspeed data; estimate wind | 200 Hz |
| Energy control | Trade throttle and pitch to hold height and airspeed | 50 Hz |
| Guidance | Follow waypoints, circle, return home | 10 Hz |
| Mission | Modes, geofence, height limit, battery reserve | 10 Hz |
| Vision interface | Accept or reject requests from the vision computer | On message |

Vision may ask for a circle or a new waypoint. The flight computer checks each request against the geofence, height, airspeed and battery limits before acting.

Failure behaviour:

- Flight computer stops: the supervisor cuts the motor and holds about 1° of rudder until the pilot takes over. In simulation, 4° ends in a spiral dive.
- Pilot radio lost: the supervisor keeps the flight computer in control, which circles briefly, returns home and circles down. In stages 1 to 4, before it may steer, the supervisor instead cuts the motor and holds the 1° turn. When the radio returns, the pilot steers at once, but the motor stays off until the throttle has been lowered once.
- GNSS lost: hold a gentle circle and alert the pilot, because the circle now drifts with the wind.
- Vision lost: continue the waypoint mission.

## Rules in the Netherlands

The design fits the open category as an automatic aircraft that a pilot supervises, not as a fully autonomous one.

- Self-built aircraft must weigh under 250 g and fly slower than 19 m/s to use the lightest rules ([EASA](https://www.easa.europa.eu/en/document-library/easy-access-rules/online-publications/easy-access-rules-unmanned-aircraft-systems?page=5)).
- The test aircraft weighs more than 250 g. Its pilot needs the [A1/A3 certificate](https://www.rdw.nl/drone/vliegbewijs-aanvragen), from an online exam, and must stay [150 m away](https://www.easa.europa.eu/en/node/119320) from uninvolved people and built-up areas. The operator must be registered.
- Autonomous operations are not allowed in the open category. The pilot must keep the aircraft in sight and be able to take control.
- The camera makes operator registration mandatory, even under 250 g. It costs €23 at the [RDW](https://www.rdw.nl/drone/exploitantnummer-aanvragen).
- The height limit is [120 m](https://business.gov.nl/regulation/drones/), and 30 m under low-flying routes.
- Many areas are closed, including some Natura 2000 sites. Check the [GoDrone map](https://www.government.nl/themes/transport/aviation/question-and-answer/aviation/where-can-i-fly-a-drone) before choosing a field.

Sight, not battery, limits range. A 50 cm aircraft is probably hard to judge beyond about 150 m, so endurance means many laps rather than long distance.

## Build and test stages

Every stage has its own result, so stopping after any of them still leaves something finished. Stages 1 to 7 use a bought Multiplex EasyStar 3: 1.37 m span, 700 g, with ailerons and the motor behind the wing. Foam gliders under 250 g were rejected, because they have little room for three boards and owners report that wind bothers them.

1. **First flight on our own board.** Build the supervisor and fly the glider manually through it. Done when: ten flights without a control fault.
2. **Simulator.** Write the flight model and a 3D view on the PC. Done when: the simulated glider can be flown by hand with the real transmitter.
3. **Flying logger.** Add the flight computer as a passenger that only records. Done when: our state estimate matches the logged flight, replayed on the PC.
4. **Simulated sensors.** Run the flight software on the bench board while the PC supplies simulated sensor values. Done when: 100 simulated flights, including sensor failures and radio loss, run in real time without a missed control step.
5. **Stabilised flight.** Let the flight computer hold bank, height and airspeed. Done when: it holds a circle hands-off, and manual control works with the flight computer halted.
6. **Waypoints.** Add guidance, geofence and return home. Done when: ten flights in a row need no pilot correction, after 100 clean simulated missions with wind and faults.
7. **Vision.** Record images, then detect on the ground, then on board, then let vision make requests. Done when: a detection changes the flight path.
8. **Compact boards.** Lay out the two small boards with the proven circuits. Done when: they pass the same bench tests as boards 1 to 3 and weigh at most 8 g together.
9. **50 cm glider.** Build the airframe, fly it by hand first and then repeat stages 5 and 6 with its own control settings. Done when: it flies a waypoint mission with vision on, and the measured glide ratio is at least 7.

Stage 2 can run while the first board is being made.

## Contractors

| Work package | Supplier type | What we deliver |
| --- | --- | --- |
| Circuit board fabrication and full assembly | Board maker with parts sourcing | Schematic, layout, parts list, test procedure |
| Foam wing and tail | CNC foam cutter | 3D model, airfoil sections, spar drawing |
| Pod and brackets | Nylon 3D printing service | 3D model with wall thickness and mass limit |
| Assembly and trimming | Experienced model aircraft builder | Assembly drawing, balance point, mass targets |

Assembly is the package most likely to be forgotten. Bonding, balancing and trimming decide whether a 50 cm glider flies, and no parts supplier does them.

## Main risks

- **Losing momentum is the largest risk.** Long stretches without a flight end hobby projects, so the first flight comes before the difficult boards.
- **Our own code will crash an aircraft.** The simulator, the bought glider and the separate override keep that cheap.
- **Contracting makes iteration slow.** Order three airframes and at least five boards per round.
- **The 50 cm glider needs everything to fit.** The compact boards cannot be measured or repaired by hand, only 7 g is spare, and no suitable motor has been found yet. If it does not work out, the software and the first three boards still fly in the bought aircraft.
- **Small objects are hard to see.** From 50 m, a camera with a 60° view covers about 58 m at 4.5 cm per pixel. Shrunk to a 192-pixel network input, that becomes 30 cm per pixel, so a person nearly disappears. Vision must process image tiles or fly lower.
- **Endurance is an estimate.** It covers level flight in calm air, without climbs. Drag and propeller efficiency are unmeasured.

## Open decisions

- [ ] What should the vision system do? Needed before board 3 is designed.
- [ ] Which field will be used, and who holds the manual control during tests?

The calculations are in the [sizing script](../sizing/sizing.py). Board drawings are in the subfolders here.
