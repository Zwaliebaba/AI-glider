# Micro glider version 1 design

25 December 2026, updated 29 December · Stefan

This project is about building the electronics and software ourselves; the finished glider is the reward, not the measure. Each stage therefore ends with something new that works. The first two boards stay on the bench; the third one flies.

The final aircraft is a bought Volantex Ranger 600, stripped to its foam and fitted with our own electronics, onboard vision and an independent manual override: 60 cm span and about 85 g. It cruises at about 6 m/s for an estimated 41 to 64 minutes in calm air with vision running. Stefan chose this on 25 December 2026 over an airframe of our own design. The [aircraft design](small-glider.md) has the details. **It is the only aircraft.** On 26 December 2026 Stefan dropped the larger test aircraft, because it would be thrown away afterwards.

## Requirements

- Flies outdoors in the Netherlands, in the EU open category.
- Follows waypoints and uses onboard vision.
- Hand launch and manual landing; neither is automated.
- Runs our own flight software on our own circuit boards; no standard boards on the aircraft.
- The small glider stays below 250 g and 19 m/s.
- Electronics and software are our own work; the airframe is bought, and the fabrication and assembly of our circuit boards are contracted.

## Airframe

Ailerons, elevator and rudder steer it. The foam shell saves us designing and contracting a wing, tail and pod.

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

Wind sets the operating limit. Fly it only below about 3 m/s, which leaves 3 m/s of ground speed for the way home. That rules out many days in the Netherlands; the simulator and the bench fill those.

## Electronics

Three processors split the work so that a crash in the flight or vision software never removes manual control.

![The pilot can always override the flight software](electronics.png)

| Function | Proposed part | Why |
| --- | --- | --- |
| Flight computer | STM32H743 | Ample speed and memory for experiments; code starts in the simulator before our board exists |
| Vision computer | STM32N6 | Built-in AI accelerator; a [published test](https://derekmolloy.ie/the-openmv-n6-a-micropython-camera-with-a-real-npu/) of this chip reports 0.75 W and about 27 frames per second |
| Camera | One, facing forward, about 0.6 megapixel with a global shutter | No image skew while the aircraft moves |
| Position | [u-blox MAX-M10S](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf) | 25 mW tracking, 0.5 g, up to 10 Hz by default |
| Airspeed | On the front board: [Sensirion SDP31](https://www.allaboutcircuits.com/news/sensirion-sdp3x-differential-pressure-sensor-vtol-functionality-drones/) | ±500 Pa range; cruise produces only about 30 Pa, so sensitivity matters |
| Battery | 1100 mAh lithium polymer, one high-voltage cell | About 3.7 Wh, 22 g |
| Supervisor | Small STM32, own regulator | Little code, tested exhaustively, rarely changed |

The inertial sensor, compass and barometer are chosen in the [design of board 2](board2-flight-vision/README.md). The small board uses the same chips. The compass sits on the front board, away from the motor wires.

### Our circuit boards

Two roomy boards come first and stay on the bench. They are too large and heavy for the Ranger 600, which gets a small board with all three processors and a front board in the nose. Board 1 was ordered at JLCPCB on 25 December 2026. On 26 December Stefan combined the flight and vision computers on board 2, which saves a production round.

**Camera, airspeed sensor and compass sit on a front board in the nose.** Stefan chose this on 29 December 2026; everything else, including the GNSS receiver, stays on the main board. The reasons are in [one board or two](small-board/split.md). Board 2 gets the same front board, on the same flat cable.

**Live flight data reach the ground through the radio receiver.** Stefan chose this on 29 December 2026 instead of a separate telemetry radio. The receiver is already connected in both directions, so the boards do not change, and the data appear on the transmitter. The [software for it](../supervisor/README.md#live-flight-data-on-the-transmitter) works in the simulator and still has to be tried with the real receiver.

**Board 2 is a large copy of the small board.** Stefan chose this on 26 December 2026. It has the same circuit, the same chips, one lithium cell and the supervisor, spread out so that every signal can be measured. What board 2 does not try is otherwise first tried in the air. The [design of board 2](board2-flight-vision/README.md) has the details.

| Board | What it teaches | Difficulty |
| --- | --- | --- |
| 1. Supervisor | Power supply, radio input, servo and motor output | Low: two layers, delivered fully assembled. Bench only |
| 2. [Large copy of the small board](board2-flight-vision/README.md) | Power from one cell; sensors, logging and GNSS; camera link, external memory and fast signals; the front board and its cable | High: six layers, delivered fully assembled; expect a second version. Bench only |
| 3. [Small board](small-board/README.md), with a front board | Supervisor, flight and vision on 35 × 22 mm, running from one lithium cell | High: six layers, parts on both sides, contacts hidden under the chips; the only one that flies |

Every board follows our [board rules](board-rules.md). The first one: the print and the order files show the direction of every part that can be turned the wrong way.

### What we build and what we buy

| Build | Buy |
| --- | --- |
| All circuit boards, schematic and layout | Radio transmitter and receiver |
| Sensor drivers and logging | Motor controller, at first |
| State estimation, control, guidance, mission | GNSS module and sensor chips |
| Simulator and ground station | Chip start-up code and compiler tools |
| Vision pipeline and model training | Neural network runtime |

Claude writes the flight software and designs the circuit boards. Stefan reviews both, orders the boards, flashes and flies.

### Bench tools

These never fly. A known-good board shows whether a fault is in our code or in our hardware, but it does not test our sensors, power supply or layout.

| Tool | Purpose | Needed for |
| --- | --- | --- |
| [STLINK-V3MINIE](https://www.st.com/en/development-tools/stlink-v3minie.html) | Loads and debugs software on our boards; its cable fits the plug on board 1 | Board 1 |
| [NUCLEO-G0B1RE](https://estore.st.com/en/nucleo-g0b1re-cpn.html), optional | Same processor family as the supervisor | Board 1 |
| [NUCLEO-N657X0-Q](https://estore.st.com/en/nucleo-n657x0-q-cpn.html) | Vision software before board 2 exists | Now |
| [STEVAL-CAM-M0I1](https://estore.st.com/en/steval-cam-m0i1-cpn.html), $39, with flat cable | Connects the camera module to that Nucleo | Now |
| [NUCLEO-H753ZI](https://www.digikey.com/en/products/detail/stmicroelectronics/NUCLEO-H743ZI2/10130892) | Reference for the flight computer; replaces the discontinued NUCLEO-H743ZI2. Its STM32H753 is an STM32H743 with added encryption | Board 2 |

Stefan ordered all of these on 26 December 2026, except the optional one, together with four camera modules.

### Simulated sensors on the bench

The flight software can be tested against simulated sensors in three steps. Each adds to the previous one, so the boards bought now stay useful.

| Step | How it works | What it tests | Extra hardware |
| --- | --- | --- | --- |
| 1. On the PC | Flight software and simulator run together | Control and mission logic | None |
| 2. On the real processor | The PC sends simulated sensor values over USB and receives servo commands back | Timing, memory use and processor-specific faults | NUCLEO-H753ZI |
| 3. On the real wiring | A second board imitates the sensor chips electrically | Sensor drivers and faults such as a silent sensor | A second Nucleo |

Step 3 has a limit: a microcontroller cannot reliably imitate the fast inertial sensor at full bus speed. That driver is tested at reduced speed and with the real sensor.

Two design rules keep this possible: all sensor access goes through one interface, and board 2 has a test plug for simulated data.

## Flight software

Everything that can run on a board is written in C, and the PC simulation compiles those same files as C. PC-only tools, such as the 3D view, sensor models and ground station, may use C++. The existing flight model stays in C. The flight code uses no dynamic memory, and the same source also runs in the desktop simulator, because hardware access sits behind one thin interface. Every change is built with warnings as errors and checked by static analysis.

| Module | Job | Rate |
| --- | --- | --- |
| Attitude control | Bank and pitch from ailerons, rudder and elevator | 200 Hz |
| State estimation | Fuse inertial, GNSS, pressure and airspeed data; estimate wind | 200 Hz |
| Speed and height | Hold airspeed with the nose and height with the motor | 200 Hz |
| Guidance | Follow waypoints, circle, return home | 200 Hz |
| Mission | Modes, geofence, height limit. The battery reserve is not built yet | 200 Hz |
| Obstacles | Remember where they stand and choose a way around them | 20 Hz |

Vision has one first job: [avoiding obstacles](obstacle-avoidance.md) such as trees and buildings. The vision computer only measures: it reports the distance to the nearest obstacle in 40 directions. The flight computer remembers them on a map and decides itself whether and how to turn. It also decides what counts for more: to miss a tree it may leave the flight area by some metres.

Failure behaviour:

- Flight computer stops: the supervisor cuts the motor and holds about 1° of rudder until the pilot takes over. In simulation, 4° ends in a spiral dive. The servo positions for this must come from the trimmed aircraft: in simulation, ailerons only half a degree off already made a larger glider land hard.
- Pilot radio lost: the supervisor keeps the flight computer in control, which returns home, circles there for 20 seconds and circles down with the motor off. The motor runs at most 150 seconds without a radio. Without a satellite position it circles down on the spot. In flights by hand, up to stage 8, the supervisor instead cuts the motor and holds the 1° turn. When the radio returns, the pilot steers at once, but the motor stays off until the throttle has been lowered once.
- Rising air: when the motor is off and the glider still climbs, it flies up to 60% faster, which more than doubles its sink.
- A sensor that keeps repeating one reading counts as silent.
- GNSS lost: hold a gentle circle and alert the pilot, because the circle now drifts with the wind.
- Vision lost, or the camera cannot see: climb to a height without obstacles and continue the waypoint mission.

## Rules in the Netherlands

The design fits the open category as an automatic aircraft that a pilot supervises, not as a fully autonomous one.

- Self-built aircraft must weigh under 250 g and fly slower than 19 m/s to use the lightest rules ([EASA](https://www.easa.europa.eu/en/document-library/easy-access-rules/online-publications/easy-access-rules-unmanned-aircraft-systems?page=5)).
- With only an aircraft under 250 g, the A1/A3 certificate and the 150 m distance from built-up areas no longer apply.
- Autonomous operations are not allowed in the open category. The pilot must keep the aircraft in sight and be able to take control.
- The camera makes operator registration mandatory, even under 250 g. It costs €23 at the [RDW](https://www.rdw.nl/drone/exploitantnummer-aanvragen).
- The height limit is [120 m](https://business.gov.nl/regulation/drones/), and 30 m under low-flying routes.
- Many areas are closed, including some Natura 2000 sites. Check the [GoDrone map](https://www.government.nl/themes/transport/aviation/question-and-answer/aviation/where-can-i-fly-a-drone) before choosing a field.

Sight, not battery, limits range. A 60 cm aircraft is probably hard to judge beyond about 150 m, so endurance means many laps rather than long distance.

## Build and test stages

Every stage has its own result, so stopping after any of them still leaves something finished. Stages 1 to 6 happen on the bench and on the ground. Our electronics fly from stage 8.

**Alongside: learn to fly.** Stefan has never flown radio control. Practise in our simulator with the real transmitter, then fly the unmodified Ranger 600 with its own transmitter and stabilisation, on days with less than 3 m/s of wind. Later, tape on extra weight in steps, up to the 85 g of the finished aircraft. Its own motor may be too weak for that, so start with glides from the hand over long grass. That shows how it flies at our weight, with none of our electronics at risk. Done when: ten launches, circuits and landings by hand without damage.

1. **Supervisor on the bench.** Board 1 with the real receiver, servos and a motor without propeller. Switch the transmitter off, stop the flight computer's signal and lower the supply. Done when: one hour without a control fault, and every failure ends in the safe setting.
2. **Simulator.** Write the flight model and a 3D view on the PC. Done when: the simulated glider can be flown by hand with the real transmitter.
3. **Logger on the ground.** Carry board 2 on foot and on a bicycle, with the airspeed tube on a stick out in front. At 23 km/h the bicycle moves as fast as the Ranger cruises. Done when: our estimate of position, heading, height and airspeed matches the route, replayed on the PC.
4. **Simulated sensors.** Run the flight software on the bench board while the PC supplies simulated sensor values and the real servos move. Done when: 100 simulated flights, including sensor failures and radio loss, run in real time without a missed control step.
5. **Power from one cell.** Motor with propeller, servos, receiver and all three computers run from the flight battery, also a cold and a nearly empty one. Done when: full throttle with all servos moving never restarts a processor, and GNSS and compass stay usable.
6. **Vision on the ground.** Record trees and buildings on foot and by bicycle, train the network, then move towards a row of trees. Done when: the software chooses a turn in time in 20 out of 20 approaches, with at most one false alarm in 30 minutes.
7. **Small board.** Put the proven circuits on a board of 35 × 22 mm, with the front board in the nose. Done when: it passes the bench tests of stages 1 and 3 to 6 again, runs an hour without a fault, and the 35 × 22 mm board weighs at most 5 g.
8. **First flights, by hand.** Fit the small board, motor and battery in the Ranger 600 and fly it through the supervisor. The autopilot and vision only record. Done when: ten flights pass without a control fault, the estimate matches the flight, and the glide ratio is at least 7.
9. **Stabilised flight.** Let the flight computer hold bank, height and airspeed, first for a few seconds at a time and at a safe height. Done when: it holds a circle hands-off, and manual control works with the flight computer halted.
10. **Waypoints.** Add guidance, geofence and return home. Done when: ten flights in a row need no pilot correction, after 100 clean simulated missions with wind and faults.
11. **Vision in flight.** First as a passenger, then turning away from virtual trees at 60 m height, and last from a real row of trees. Done when: it turns away in 20 out of 20 approaches, with at most one false alarm in 30 minutes.

Stage 2, and stage 4 on the NUCLEO-H753ZI, need none of our boards, so work continues while they are made. The [software](../flight/README.md) for stages 3, 9 and 10 already flies in the simulator: state estimation, holding bank, height and speed, and flying waypoints inside an area.

### What only a flight can show

The bench covers software faults, sensor drivers, power dips, radio loss and most of vision. These questions remain open until the small board flies:

| Not testable before | How we limit it |
| --- | --- |
| How the Ranger responds to its controls | Measure and weigh it, then fly simulated copies that are up to 30% off in mass, drag and control effect. The autopilot must handle all of them |
| Flying at 85 g instead of 60 g | The unmodified Ranger with added weight |
| Air pressure at the tube and the barometer in flight | Compare with GNSS speed in both directions in stage 8, before the autopilot uses it |
| Vibration and turbulence | Run the motor in the real shell on the bench and compare the sensors with the motor off |
| Tuning of the autopilot | Start with small control movements at 40 m or higher; the pilot takes over with one switch |
| The camera's view from the air, with bank and pitch | Record as a passenger before it may cause turns |
| The small board as a whole | It carries supervisor and computers together, so one short circuit can end manual control. Repeat all bench tests, also after shaking and warming it, and order five |

**Rules for the first flights:** wind below 2 m/s, an open field with long grass, and a range check on the ground first. Change one thing per flight, and read the log before the next one. Stefan flies a stage only when the unmodified Ranger has become routine. Keep a second Ranger 600 and at least two finished small boards ready, so that a crash costs days and not a production round.

## Contractors

| Work package | Supplier type | What we deliver |
| --- | --- | --- |
| Circuit board fabrication and full assembly | Board maker with parts sourcing | Schematic, layout, parts list, test procedure |
| Motor mount and brackets | Nylon 3D printing service | 3D model with wall thickness and mass limit |
| Assembly and trimming | Experienced model aircraft builder | Drawing of the conversion, balance point, mass targets |

Assembly is the package most likely to be forgotten. Converting, balancing and trimming decide whether the small glider flies, and no parts supplier does them.

## Main risks

- **Losing momentum is the largest risk.** Without a test aircraft our own electronics fly only after three board designs. So every bench stage has a visible result of its own, and Stefan flies the unmodified Ranger meanwhile.
- **Our own code will crash an aircraft.** The simulator, the separate override and a spare aircraft keep that affordable.
- **The hardest board makes the first flight.** Board 2 tries its circuit first, but its layout and our autopilot then meet the air together. See [what only a flight can show](#what-only-a-flight-can-show).
- **Contracting makes iteration slow.** Order at least five boards per round, and keep a second Ranger 600.
- **The Ranger 600 needs everything to fit.** The first measurements from photos are [tight](small-glider.md#the-space-inside), the small board cannot be measured or repaired by hand, only 6 g is spare, and no suitable motor has been found yet. If it does not work out, there is no other aircraft to fall back on: we would then look for a larger shell that carries board 2.
- **Thin obstacles stay invisible.** At 30 m a tree is 70 pixels wide for the network, but a branch or a power line is less than half a pixel. Flying above obstacles, forbidden zones on the map and the pilot remain the real protection.
- **Endurance is an estimate.** It covers level flight in calm air, without climbs. Drag and propeller efficiency are unmeasured.

## Open decisions

- [ ] Which field will be used, and who holds the manual control during tests?

The calculations are in the [sizing script](../sizing/sizing.py). Board drawings are in the subfolders here.
