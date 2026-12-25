# Micro glider version 1 design

25 December 2026 · Stefan

This project is about building the electronics and software ourselves; the finished glider is the reward, not the measure. Each stage therefore ends with something new that flies or runs, starting with a control board of our own design in a bought glider.

The target aircraft is an 80 cm, 176 g powered glider with its own flight computer, a separate vision computer and an independent manual override. It cruises at about 7 m/s for an estimated 97 to 162 minutes in calm air with vision running. A smaller variant is worked out in [50 cm version](glider-50cm.md).

## Requirements

- Flies outdoors in the Netherlands, in the EU open category.
- Follows waypoints and uses onboard vision.
- Hand launch and manual landing; neither is automated.
- Runs our own flight software on our own circuit boards; no standard boards on the aircraft.
- Stays below 250 g and 19 m/s.
- Electronics and software are our own work; airframe parts and the fabrication and assembly of our circuit boards are contracted.

## Airframe

The wing has upturned tips and no ailerons; rudder and elevator steer. The airframe should then tend to level itself if the flight software resets, and it needs only two servos. The price is slower roll response in gusts.

| Item | Choice |
| --- | --- |
| Span and mean chord | 800 mm × 120 mm, 9.6 dm² |
| Wing | CNC-cut foam core, carbon spar, glass or film skin |
| Fuselage | Printed nylon pod on a carbon tube boom |
| Propulsion | One brushless motor, folding propeller, matched to a single cell |
| Battery | One 18650 lithium-ion cell |
| Speed | Stall about 5.5 m/s, cruise about 7 m/s |
| Glide ratio | 8 to 11 |
| Turn radius at 30° bank | about 8.5 m |

Target masses, all estimates until parts are weighed:

| Part | Mass (g) |
| --- | --- |
| Battery | 48 |
| Wing | 38 |
| Fuselage, boom and tail | 26 |
| Contingency | 16 |
| Motor, propeller, motor controller | 12 |
| Flight computer and supervisor | 12 |
| Camera and vision computer | 10 |
| GNSS antenna, airspeed probe, wiring | 8 |
| Two servos | 6 |
| Total | 176 |

The cell choice matters more than any aerodynamic refinement. A lithium-polymer pack of the same mass gives 52 to 87 minutes. The weakness is power: a 2 m/s climb needs 11 to 18 W, or about 5 A from one cell at worst.

Wind sets the operating limit. Fly version 1 only below about 4 m/s, which leaves 3 m/s of ground speed for the way home.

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
| Battery | [Molicel M35A](https://www.simpower.co.nz/wp-content/uploads/2023/05/INR18650M35A-Datasheet.pdf) | 12.5 Wh, 48 g maximum, 10 A continuous |
| Supervisor | Small STM32, own regulator | Little code, tested exhaustively, rarely changed |

The inertial sensor, compass and barometer are chosen during the design of board 2. The mass targets assume the combined board; three separate boards will be heavier and use part of the contingency.

### Our circuit boards

Three separate boards come before one light combined board. Each is small enough to finish, test and redo without holding up the others. Board 1 was ordered at JLCPCB on 25 December 2026.

| Board | What it teaches | Difficulty |
| --- | --- | --- |
| 1. Supervisor | Power supply, radio input, servo and motor output | Low: two layers, delivered fully assembled |
| 2. Flight computer | Sensor buses, clean power, logging, GNSS placement | Medium: four layers, delivered fully assembled |
| 3. Vision computer | Camera interface, external memory, fast signals | High: designed last, after boards 1 and 2 work; expect more than one revision |
| 4. Combined board | Miniaturising all three to the mass target | High: optional finale |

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

- Flight computer stops: the supervisor cuts the motor and holds about 1° of rudder until the pilot takes over. In simulation, 5° ends in a spiral dive.
- Pilot radio lost: the supervisor keeps the flight computer in control, which circles briefly, returns home and circles down. In stages 1 to 4, before it may steer, the supervisor instead cuts the motor and holds the 1° turn. When the radio returns, the pilot steers at once, but the motor stays off until the throttle has been lowered once.
- GNSS lost: hold a gentle circle and alert the pilot, because the circle now drifts with the wind.
- Vision lost: continue the waypoint mission.

## Rules in the Netherlands

The design fits the open category as an automatic aircraft that a pilot supervises, not as a fully autonomous one.

- Self-built aircraft must weigh under 250 g and fly slower than 19 m/s to use the lightest rules ([EASA](https://www.easa.europa.eu/en/document-library/easy-access-rules/online-publications/easy-access-rules-unmanned-aircraft-systems?page=5)).
- Autonomous operations are not allowed there. The pilot must keep the aircraft in sight and be able to take control.
- The camera makes operator registration mandatory, even under 250 g. It costs €23 at the [RDW](https://www.rdw.nl/drone/exploitantnummer-aanvragen).
- The height limit is [120 m](https://business.gov.nl/regulation/drones/), and 30 m under low-flying routes.
- Many areas are closed, including some Natura 2000 sites. Check the [GoDrone map](https://www.government.nl/themes/transport/aviation/question-and-answer/aviation/where-can-i-fly-a-drone) before choosing a field.

Sight, not battery, limits range. An 80 cm aircraft is hard to judge beyond a few hundred metres, so long endurance means many laps rather than long distance.

## Build and test stages

Every stage has its own result, so stopping after any of them still leaves something finished. Stages 1 to 6 use a bought foam motor glider, because a crash there costs little. Keep it under 250 g with our electronics on board, or stricter rules apply.

1. **First flight on our own board.** Build the supervisor and fly the glider manually through it. Done when: ten flights without a control fault.
2. **Simulator.** Write the flight model and a 3D view on the PC. Done when: the simulated glider can be flown by hand with the real transmitter.
3. **Flying logger.** Add the flight computer as a passenger that only records. Done when: our state estimate matches the logged flight, replayed on the PC.
4. **Simulated sensors.** Run the flight software on the bench board while the PC supplies simulated sensor values. Done when: 100 simulated flights, including sensor failures and radio loss, run in real time without a missed control step.
5. **Stabilised flight.** Let the flight computer hold bank, height and airspeed. Done when: it holds a circle hands-off, and manual control works with the flight computer halted.
6. **Waypoints.** Add guidance, geofence and return home. Done when: ten flights in a row need no pilot correction, after 100 clean simulated missions with wind and faults.
7. **Custom airframe.** Move the electronics into the 80 cm glider. Done when: measured glide ratio is at least 8.
8. **Vision.** Record images, then detect on the ground, then on board, then let vision make requests. Done when: a detection changes the flight path.
9. **Combined board.** Optional: merge the three boards and meet the mass target.

Stage 2 can run while the first board is being made.

## Contractors

| Work package | Supplier type | What we deliver |
| --- | --- | --- |
| Circuit board fabrication and full assembly | Board maker with parts sourcing | Schematic, layout, parts list, test procedure |
| Foam wing and tail | CNC foam cutter | 3D model, airfoil sections, spar drawing |
| Pod and brackets | Nylon 3D printing service | 3D model with wall thickness and mass limit |
| Assembly and trimming | Experienced model aircraft builder | Assembly drawing, balance point, mass targets |

Assembly is the package most likely to be forgotten. Bonding, balancing and trimming decide whether an 80 cm glider flies, and no parts supplier does them.

## Main risks

- **Losing momentum is the largest risk.** Long stretches without a flight end hobby projects, so the first flight comes before the difficult boards.
- **Our own code will crash an aircraft.** The simulator, the bought glider and the separate override keep that cheap.
- **Contracting makes iteration slow.** Order three airframes and at least five boards per round.
- **Small objects are hard to see.** From 50 m, a camera with a 60° view covers about 58 m at 4.5 cm per pixel. Shrunk to a 192-pixel network input, that becomes 30 cm per pixel, so a person nearly disappears. Vision must process image tiles or fly lower.
- **Endurance is an estimate.** It covers level flight in calm air, without climbs. Drag and propeller efficiency are unmeasured.

## Open decisions

- [ ] What should the vision system do? Needed before board 3 is designed.
- [ ] Which field will be used, and who holds the manual control during tests?

The calculations are in the [sizing script](../sizing/sizing.py). Board drawings are in the subfolders here.
