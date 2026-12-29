# The small glider: a Ranger 600 with our own electronics

25 December 2026 · Stefan

**The final aircraft is a Volantex Ranger 600, stripped to its foam and fitted with our own board, motor and battery: 60 cm span, about 85 g, an estimated 41 to 64 minutes with vision on.** Stefan chose it on 25 December 2026 instead of a glider of our own design. The [project plan](glider-design.md) covers software, rules and stages.

All masses and flight times are estimates. The empty shell and the wing area are guesses until we have one to weigh and measure.

## The aircraft

| | As sold | With our parts |
| --- | --- | --- |
| Span | 600 mm | 600 mm |
| Mass | 60 g | 85 g, of which 6 g is reserve |
| Motor | 10 mm brushed | Brushless, for one cell |
| Propeller | 65 mm | 65 mm |
| Battery | 400 mAh | 1100 mAh lithium polymer, 22 g |
| Cruise and stall speed | about 5.4 and 4.3 m/s | about 6.4 and 5.1 m/s |
| Flight time with vision on | | 41 to 64 min |
| Flight time with vision off | | 50 to 88 min |
| Power for a 2 m/s climb | | 7 to 12 W |

Span, mass, motor, propeller and battery as sold come from a [specification list](https://www.skyraccoon.com/aircraft/Volantex-RC_Ranger-600-Stunt_761-2). It is the Stunt version, with ailerons, elevator and rudder.

| Part | Mass (g) |
| --- | --- |
| Foam shell with tail | 34 |
| Battery | 22 |
| Motor, propeller, motor controller | 8 |
| Reserve | 6 |
| Receiver, GNSS antenna, airspeed probe, wiring | 5 |
| Three servos | 4.6 |
| Electronics board | 4 |
| Camera | 1.5 |
| Total | 85 |

## What can still stop it

- **It flies about 40% heavier than designed.** The estimated stall speed rises by a fifth, and nobody has tested the foam at that weight.
- **The space inside is unknown.** No seller publishes it. The battery it comes with is [38 × 19 × 7 mm](https://ozrc.com.au/products/volantex-ranger-600-epp-ready-to-fly-glider-vt761-2); ours is 56 × 26 × 8 mm, and the board is 35 × 22 mm.
- **The propeller sits behind the pod.** The space there probably limits it to about 65 mm, which costs roughly 10% efficiency against a 100 mm one. It does stay clear of the camera and of the ground.
- **The balance may not work out.** Our battery is more than twice as heavy as the original, and has to go where the aircraft still balances.
- **Wind.** Fly only below about 3 m/s.

So first buy one, weigh it and measure it. If the battery does not fit, a smaller one costs flight time; if the board does not fit, we change its outline before the layout starts.

## One cell, not two

| | One cell | Two cells |
| --- | --- | --- |
| Battery | 1100 mAh, 22 g | 450 mAh, 26 g |
| Total mass | 85 g | 90 g |
| Flight time with vision | 41 to 64 min | 35 to 55 min |

Climbing takes about 3 A from one cell, which a small brushless motor can handle. Two small cells store less energy per gram and need an extra converter. They would only help to power board 1, which needs 5 V and stays on the bench.

## One board of 35 × 22 mm

**All computers fit on one board of about 4 g, half the area of the two boards we planned before and slightly smaller than the all-in-one unit of a small bought aircraft.** Stefan chose this version on 25 December 2026. The sizes in the table come from adding up part areas. For version C we also [placed the real parts](small-board/README.md) on 26 December: they fit, but it is not certain yet that all connections do. On 29 December Stefan chose to move [camera, airspeed sensor and compass to a front board](small-board/split.md) in the nose.

![The boards at the same scale](electronics-size.png)

| Version | Size (mm) | Area (mm²) | Mass | What it costs |
| --- | --- | --- | --- | --- |
| A. Earlier design, two boards with a cable | 44 × 24 and 22 × 24 | 1584 | 7.2 g | |
| B. Two boards, smaller parts | 26 × 22 and 21 × 12 | 824 | 4.1 g | Harder to measure and repair |
| **C. One board (chosen)** | **35 × 22** | **770** | **4.0 g** | As B; every new computer version also renews the supervisor |
| D. C without the STM32H743 | 31 × 22 | 682 | 3.5 g | A vision crash also stops the autopilot |
| E. D with the finest chip packages | 28 × 22 | 616 | 3.2 g | As D; laser-drilled holes, which make the board more expensive |
| F. C with radio receiver and motor controller | 42 × 22 | 924 | 4.8 g | Larger board, motor noise beside the sensors, saves only about 1 g elsewhere |

By that estimate the parts cover about half of both sides in versions B to F. The trial placement of version C comes to 57% and 54%, because its plugs are larger than estimated.

**Where the space goes.** The processors are not the problem. Cable plugs, resistors and capacitors, voltage converters and the GNSS receiver take most of it. Version C is smaller through these changes:

- Resistors and capacitors of 0.6 × 0.3 mm (size 0201) instead of larger ones. JLCPCB [places them](https://jlcpcb.com/capabilities/pcb-assembly-capabilities).
- Smaller memory chips: 4 × 4 mm for the flight log and 6 × 5 mm for the vision program. The log chip of 16 MB holds 44 minutes at 6 kB/s, or 67 minutes at 4 kB/s.
- Fewer plugs: one board needs no cable between computer and supervisor. Everything outside the board still plugs in, so nobody has to solder.
- Smaller converters, and one flat cable to program all three processors instead of separate plugs.

**What stays.** The supervisor keeps its own processor and its own power supply on its own part of the board, so a software crash cannot take manual control away. A short circuit or broken board now can. The cable between the boards disappears as a weak point.

**What the comparison leaves out.** An [E-flite unit](https://www.towerhobbies.com/product/receiver-brushless-esc-unit-with-as3x-and-safe-umx-cessna-182/EFLU5864.html) of 35 × 25 mm and 6 g contains a receiver, stabiliser and motor controller. Ours keeps receiver and motor controller separate, but adds satellite navigation, vision, logging and an independent supervisor.

**Parts that do not work out**

- The [u-blox MIA-M10Q](https://www.u-blox.com/en/product/mia-m10-series) would save about 75 mm², but u-blox lists it as no longer available. The MAX-M10S stays.
- The STM32N6 in its [6 × 6 mm package](https://www.st.com/en/microcontrollers-microprocessors/stm32n657a0.html) needs laser-drilled holes. The 8 × 8 mm one avoids them for 2 mm of extra board length. In December 2026 Mouser had [1,058 in stock](https://www.findchips.com/search/STM32N657Z0H3Q).

### What changes from board 1

- There is no 5 V supply. Everything runs from one lithium cell of 3.3 to 4.35 V, so the board needs its own converters. Only the receiver may need 5 V.
- The servos run directly on the cell, which allows servos that are specified from 3.7 V. Below about 3.5 V under load they are outside their specification, so the motor must be cut in time.
- The supervisor's software stays the same apart from the supply voltage limits.

**What JLCPCB can make.** Six layers at 0.8 mm and parts on both sides are within its [assembly limits](https://jlcpcb.com/capabilities/pcb-assembly-capabilities). Boards this small go in a frame of at least 70 × 70 mm, as with board 1.

## Order of work

1. Buy a [Ranger 600](https://www.volantexrc.eu/volantexrc-ranger600-stunt-4ch-remote-control-plane-with-gyro-761-2swrb2-rtf-white-p-408.html), €92.85 with transmitter. Stefan chose on 26 December to order it now. Then [weigh and measure it](measurements.md).
2. Boards 1 and 2, tested on the bench, on foot and by bicycle. [Board 2](board2-flight-vision/README.md) is a large copy of the small board.
3. The 35 × 22 mm board, in an outline that fits the measured shell.
4. Strip the shell, fit motor, battery and board, and balance it. Keep a second, complete Ranger 600: one to practise with, one to convert. Buy it when the small board is ordered, once the first one has been measured.

Going straight to the small board would save at least one more round, but six layers with hidden contacts leave no room to measure or repair. A mistake then costs a complete new order.

**Our electronics make their first flight in this aircraft.** Stefan dropped the larger test aircraft on 26 December 2026. Boards 1 and 2 cannot fly here: only 6 g is spare, and board 1 alone is 36 mm wide. The plan lists [what only a flight can show](glider-design.md#what-only-a-flight-can-show) and how we limit those risks.

## Not settled

- **Motor.** It needs about 0.75 N of static thrust from a single cell with a 65 mm propeller, and has not been chosen. That takes about 15 W at rest and 9 W in a climb, so the motor and its controller must handle 5 A for a moment. The climb falls from 2 m/s with a full battery to 0.9 m/s with 10% left.
- **Servos.** The original ones may use a plug or signal of their own. Otherwise three standard servos of about 1.5 g replace them.
- **GNSS antenna.** Small antennas receive worse without a few centimetres of metal below them. It may have to go in the wing, away from the board.
- **Heat.** Three processors in a closed shell need a small air inlet.

## Fly it

The [simulator](../simulator/README.md) does not have the Ranger 600 yet. It flies the 50 cm, 81 g glider we designed before, which has nearly the same speed. The Ranger gets its own model once it has been measured. The calculations are in [sizing.py](../sizing/sizing.py) and [compact_boards.py](../sizing/compact_boards.py).
