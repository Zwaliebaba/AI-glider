# The small glider: a Ranger 600 with our own electronics

25 December 2026, updated 29 December · Stefan

**The final aircraft is a Volantex Ranger 600, stripped to its foam and fitted with our own boards, motor and battery: 60 cm span, about 85 g, an estimated 41 to 64 minutes with vision on.** Stefan chose it on 25 December 2026 instead of a glider of our own design. The [project plan](glider-design.md) covers software, rules and stages.

All masses and flight times are estimates. The empty shell and the wing area are guesses until ours is weighed and measured. The first Ranger 600 arrived on 29 December 2026.

## The aircraft

| | As sold | With our parts |
| --- | --- | --- |
| Span | 600 mm | 600 mm |
| Mass | 60 g | 85 g, of which 6 g is reserve |
| Motor | 10 mm brushed | Brushless, for one cell |
| Propeller | 65 mm | 65 mm |
| Battery | One cell, 400 mAh | 1100 mAh lithium polymer, 22 g |
| Cruise and stall speed | about 5.4 and 4.3 m/s | about 6.4 and 5.1 m/s |
| Flight time with vision on | | 41 to 64 min |
| Flight time with vision off | | 50 to 88 min |
| Power for a 2 m/s climb | | 7 to 12 W |

Span, mass, motor, propeller and battery as sold come from a [specification list](https://www.skyraccoon.com/aircraft/Volantex-RC_Ranger-600-Stunt_761-2). It is the Stunt version, with ailerons, elevator and rudder. The label on the battery of our own Ranger confirms one cell of 400 mAh.

| Part | Mass (g) |
| --- | --- |
| Foam shell with tail | 34 |
| Battery | 22 |
| Motor, propeller, motor controller | 8 |
| Reserve | 6 |
| Receiver, GNSS antenna, airspeed probe, wiring | 5 |
| Three servos | 4.6 |
| Main board | 4 |
| Camera on its board in the nose | 1.5 |
| Total | 85 |

The [front board](small-board/split.md#weight) with airspeed sensor and compass adds about 0.3 g to this, taken from the reserve. With the receiver we have (3 g) and a longer main board, the [layout](ranger-layout.md) adds up to 83 g, so only about 2 g of the reserve is left.

## What can still stop it

- **It flies about 40% heavier than designed.** The estimated stall speed rises by a fifth, and nobody has tested the foam at that weight.
- **The space inside is tight.** Our battery of 56 × 26 × 8 mm is about as wide as the hatch opening. See [the space inside](#the-space-inside).
- **The propeller sits behind the pod.** The space there probably limits it to about 65 mm, which costs roughly 10% efficiency against a 100 mm one. It does stay clear of the camera and of the ground.
- **The balance may not work out.** Our battery is more than twice as heavy as the original, so it has to sit [closer to the wing](ranger-layout.md#the-battery-cannot-go-in-front).
- **Wind.** Fly only below about 3 m/s.

If the battery does not fit, a smaller one costs flight time; if the board does not fit, we change its outline before the layout starts.

## The space inside

**These numbers are provisional.** Except for the 9 cm, they were read from Stefan's photos of 29 December 2026, with a tape measure in view, and can be a few millimetres off. The [measurements](measurements.md) replace them.

| | Reading |
| --- | --- |
| Hatch opening | 100 to 110 mm long, about 25 mm wide inside at the widest point |
| Depth to the rim of the hatch | About 30 mm |
| Two foam tabs in the opening | Only about 10 mm between them |
| Original board | About 33 × 22 mm, close to our 35 × 22 mm |
| Behind the original board | A skewer goes about 9 cm back along the floor. Width and height there are unknown |
| Original battery | 8 × 20 × 35 mm, from the type number 802035 on its label |

**The two tail servos are fixed to the original board** and move the tail with two steel wires. If that board goes, they go too, and they probably cannot be reused. The third servo, for the ailerons, sits separately in the body under the wing and can probably stay.

**Proposed layout, not decided yet: [where every part sits](ranger-layout.md),** with a drawing at 1:1. The battery stands on its edge in the middle, our board and new tail servos sit behind it under the wing, and the front board sits in the nose. An earlier proposal had the battery in front, but the aircraft would then balance about 13 mm too far forward. Open points:

- The space under the wing. Nobody has seen it, because it cannot be reached without cutting.
- How to open the body. Our advice is a lid in the belly, so that the wing can stay glued on.
- The motor wires run there. That is one reason why the compass is in the nose.
- Closed foam keeps the heat of the board in.

## One cell, not two

| | One cell | Two cells |
| --- | --- | --- |
| Battery | 1100 mAh, 22 g | 450 mAh, 26 g |
| Total mass | 85 g | 90 g |
| Flight time with vision | 41 to 64 min | 35 to 55 min |

Climbing takes about 3 A from one cell, which a small brushless motor can handle. Two small cells store less energy per gram and need an extra converter. They would only help to power board 1, which needs 5 V and stays on the bench.

## One main board of 35 × 22 mm

**All computers fit on one board of about 4 g, half the area of the two boards of the earlier design and slightly smaller than the all-in-one unit of a small bought aircraft.** Stefan chose this version on 25 December 2026. The sizes in the table come from adding up part areas. For version C we also [placed the real parts](small-board/README.md) on 26 December: they fit, but it is not certain yet that all connections do. On 29 December Stefan chose to put [camera, airspeed sensor and compass on a front board](small-board/split.md) in the nose. The table was made before that and counts the airspeed sensor and the compass on the main board.

![The boards at the same scale](electronics-size.png)

| Version | Size (mm) | Area (mm²) | Mass | What it costs |
| --- | --- | --- | --- | --- |
| A. Earlier design, two boards with a cable | 44 × 24 and 22 × 24 | 1584 | 7.2 g | |
| B. Two boards, smaller parts | 26 × 22 and 21 × 12 | 824 | 4.1 g | Harder to measure and repair |
| **C. One board (chosen)** | **35 × 22** | **770** | **4.0 g** | As B; every new computer version also renews the supervisor |
| D. C without the STM32H743 | 31 × 22 | 682 | 3.5 g | A vision crash also stops the autopilot |
| E. D with the finest chip packages | 28 × 22 | 616 | 3.2 g | As D; laser-drilled holes, which make the board more expensive |
| F. C with radio receiver and motor controller | 42 × 22 | 924 | 4.8 g | Larger board, motor noise beside the sensors, saves only about 1 g elsewhere |

By that estimate the parts cover about half of both sides in versions B to F. The trial placement of the main board, without airspeed sensor and compass, comes to 56% and 51%, because its plugs are larger than estimated.

**Where the space goes.** The processors are not the problem. Cable plugs, resistors and capacitors, voltage converters and the GNSS receiver take most of it. Version C is smaller through these changes:

- Resistors and capacitors of 0.6 × 0.3 mm (size 0201) instead of larger ones. JLCPCB [places them](https://jlcpcb.com/capabilities/pcb-assembly-capabilities).
- Smaller memory chips: 4 × 4 mm for the flight log and 6 × 5 mm for the vision program. The log chip of 16 MB holds 44 minutes at 6 kB/s, or 67 minutes at 4 kB/s.
- Fewer plugs: computer and supervisor on one board need no cable between them. Everything outside the board still plugs in, so nobody has to solder.
- Smaller converters, and one flat cable to program all three processors instead of separate plugs.

**What stays.** The supervisor keeps its own processor and its own power supply on its own part of the board, so a software crash cannot take manual control away. A short circuit or broken board now can. The cable between computer and supervisor disappears as a weak point. The cable to the front board is a new one: if it comes loose, the simulated glider [flies on](small-board/split.md#if-the-cable-comes-loose) without camera, airspeed sensor and compass.

**What the comparison leaves out.** An [E-flite unit](https://www.towerhobbies.com/product/receiver-brushless-esc-unit-with-as3x-and-safe-umx-cessna-182/EFLU5864.html) of 35 × 25 mm and 6 g contains a receiver, stabiliser and motor controller. Ours keeps receiver and motor controller separate, but adds satellite navigation, vision, logging and an independent supervisor.

**Parts that do not work out**

- The [u-blox MIA-M10Q](https://www.u-blox.com/en/product/mia-m10-series) would save about 75 mm², but u-blox lists it as no longer available. The MAX-M10S stays.
- The STM32N6 in its [6 × 6 mm package](https://www.st.com/en/microcontrollers-microprocessors/stm32n657a0.html) needs laser-drilled holes. We hoped that the 8 × 8 mm one avoids them, but on 35 × 22 mm it [needs them too](small-board/README.md#does-it-fit). In December 2026 Mouser had [1,058 in stock](https://www.findchips.com/search/STM32N657Z0H3Q).

### What changes from board 1

- There is no 5 V supply. Everything runs from one lithium cell of 3.3 to 4.35 V, so the board needs its own converters. Only the receiver may need 5 V.
- The servos run directly on the cell, which allows servos that are specified from 3.7 V. Below about 3.5 V under load they are outside their specification, so the motor must be cut in time.
- The supervisor's software stays the same, apart from the supply voltage limits and [stopping the motor on an empty battery](../supervisor/README.md#empty-battery).

**What JLCPCB can make.** Six layers at 0.8 mm and parts on both sides are within its [assembly limits](https://jlcpcb.com/capabilities/pcb-assembly-capabilities). Boards this small go in a frame of at least 70 × 70 mm, as with board 1.

## Order of work

1. Buy a [Ranger 600](https://www.volantexrc.eu/volantexrc-ranger600-stunt-4ch-remote-control-plane-with-gyro-761-2swrb2-rtf-white-p-408.html), €92.85 with transmitter. **It arrived on 29 December 2026.** Next: [weigh and measure it](measurements.md).
2. Boards 1 and 2, tested on the bench, on foot and by bicycle. [Board 2](board2-flight-vision/README.md) is a large copy of the small board.
3. The 35 × 22 mm board and its front board, in outlines that fit the measured shell.
4. Strip the shell, fit motor, battery, servos and boards, and balance it. Keep a second, complete Ranger 600: one to practise with, one to convert. Buy the second one when the small board is ordered, once the first one has been measured.

Going straight to the small board would save at least one more round, but six layers with hidden contacts leave no room to measure or repair. A mistake then costs a complete new order.

**Our electronics make their first flight in this aircraft.** Stefan dropped the larger test aircraft on 26 December 2026. Boards 1 and 2 cannot fly here: only 6 g is spare, and board 1 alone is 36 mm wide. The plan lists [what only a flight can show](glider-design.md#what-only-a-flight-can-show) and how we limit those risks.

## Not settled

- **Motor.** It needs about 0.75 N of static thrust from a single cell with a 65 mm propeller, and has not been chosen. That takes about 15 W at rest and 9 W in a climb, so the motor and its controller must handle 5 A for a moment. The climb falls from 2 m/s with a full battery to 0.9 m/s with 10% left.
- **Servos.** Two new servos of about 1.5 g for the tail, because the original ones are [part of the original board](#the-space-inside). They need a mount of their own at the ends of the steel wires. The aileron servo has the usual three wires, but its plug and signal are not checked yet.
- **GNSS antenna.** Small antennas receive worse without a few centimetres of metal below them. It may have to go in the wing, away from the board.
- **Heat.** Three processors in a closed shell need a small air inlet.

## Fly it

The [simulator](../simulator/README.md) does not have the Ranger 600 yet. It flies the 50 cm, 81 g glider we designed before, which has nearly the same speed. The Ranger gets its own model once it has been measured. The calculations are in [sizing.py](../sizing/sizing.py) and [compact_boards.py](../sizing/compact_boards.py).
