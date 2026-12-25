# 50 cm glider

25 December 2026 · Stefan

**This is the aircraft we are building: 50 cm, about 81 g, with our own computer and vision on board. It flies an estimated 44 to 66 minutes.** It needs compact boards that we can only design well after boards 1, 2 and 3 have worked. The [project plan](glider-design.md) covers software, rules and stages.

All masses and flight times are estimates. Nothing has been weighed or flown.

![Top view and the inside of the pod](glider-50cm.png)

## Compared with 80 cm

Stefan chose the 50 cm glider with the light battery on 25 December 2026. The table shows what that costs and gains against the 80 cm version we dropped.

| | 50 cm | 80 cm |
| --- | --- | --- |
| Mass | 81 g | 176 g |
| Wing | 500 × 110 mm | 800 × 120 mm |
| Battery | 1100 mAh lithium polymer, 22 g | One 18650 cell, 48 g |
| Cruise and stall speed | 6.2 and 5.0 m/s | 6.9 and 5.5 m/s |
| Flight time with vision on | 44 to 66 min | 97 to 162 min |
| Flight time with vision off | 54 to 92 min | 110 to 203 min |
| Glide ratio | 7 to 9 | 8 to 11 |
| Power for a 2 m/s climb | 7 to 10 W | 11 to 18 W |
| Response to 10° of rudder: time to 30° of bank | 0.9 s | 1.4 s |
| Mass left for changes | 7 g | 16 g |

- **The electronics now matter.** Computers, radio and vision use 1.35 W, a third to half of all power in cruise. Switching vision off between pictures is the cheapest way to fly longer.
- **It is quicker to upset.** In the simulation it banks one and a half times as fast. The first tail was too small: two degrees of down elevator led to a dive. The tail is now relatively larger, at 23% of the wing area instead of 14%.
- **It is harder to see.** My guess is that about 150 m is the practical limit.

## Mass

| Part | Mass (g) |
| --- | --- |
| Battery | 22 |
| Wing, foam with a carbon spar | 17 |
| Pod, boom and tail | 10 |
| Motor, folding propeller, motor controller | 8 |
| Contingency | 7 |
| Computer: flight and vision | 5.5 |
| Receiver, GNSS antenna, airspeed probe, wiring | 5 |
| Two servos of 1.5 g | 3 |
| Supervisor | 2 |
| Camera | 1.5 |
| Total | 81 |

## Two boards with a cable

This follows Stefan's idea: one integrated computer, and a separate supervisor beside it.

| | Computer | Supervisor |
| --- | --- | --- |
| Size | 44 × 24 mm, 0.8 mm thick | 22 × 24 mm, 0.8 mm thick |
| Layers | 6, parts on both sides | 4, parts on both sides |
| Mass | about 5 g | about 2 g |
| Contents | STM32H743 for flight, STM32N6 for vision, sensors, GNSS receiver, memory, camera plug | STM32G0B1 as on board 1, own power supply, plugs for receiver, servos and motor |
| Parts cover | 44% of both sides | 35% of both sides |

- **Keeping them separate is right.** The supervisor stays small and unchanged while the computer gets new versions, and a fault on the computer cannot take the supervisor's power supply with it.
- **Two processors stay on the computer.** The STM32N6 could also fly the aircraft, but then a crash in the vision software would stop the flight software too.
- **The cable is a new weak point.** It carries only the serial link and ground, not power. If it comes loose, the supervisor sees that the computer is silent and takes over, as it already does on board 1.
- **One behind the other is better than side by side.** The pod then stays 34 mm wide and still balances, with its nose 75 mm ahead of the wing's quarter chord. Side by side also works, but adds about 4% drag.

**What changes from board 1**

- There is no 5 V supply. Everything runs from one lithium cell of 3.3 to 4.35 V, so the supervisor needs its own converters. Only the receiver may need 5 V.
- The servos run directly on the cell, which allows servos that are specified from 3.7 V. Below about 3.5 V under load they are outside their specification, so the motor must be cut in time.
- The supervisor's software stays the same apart from the supply voltage limits.

**What JLCPCB can make.** Six layers at 0.8 mm, contacts under the chip at 0.3 mm spacing and parts on both sides are all within its [assembly limits](https://jlcpcb.com/capabilities/pcb-assembly-capabilities). Boards this small go in a frame of at least 70 × 70 mm, as with board 1.

## Smaller electronics

**All electronics fit on one board of 35 × 22 mm and about 4 g, half the area of the two boards above and slightly smaller than the all-in-one unit of a small bought aircraft.** This is a proposal, not yet chosen. The sizes come from adding up part areas, not from a finished layout.

![The boards at the same scale](electronics-size.png)

| Version | Size (mm) | Area (mm²) | Mass | What it costs |
| --- | --- | --- | --- | --- |
| A. Design above | 44 × 24 and 22 × 24 | 1584 | 7.2 g | |
| B. Two boards, smaller parts | 26 × 22 and 21 × 12 | 824 | 4.1 g | Harder to measure and repair |
| **C. One board (proposal)** | **35 × 22** | **770** | **3.9 g** | As B; every new computer version also renews the supervisor |
| D. C without the STM32H743 | 31 × 22 | 682 | 3.5 g | A vision crash also stops the autopilot |
| E. D with the finest chip packages | 28 × 22 | 616 | 3.1 g | As D; laser-drilled holes, which make the board more expensive |
| F. C with radio receiver and motor controller | 42 × 22 | 924 | 4.7 g | Larger board, motor noise beside the sensors, saves only about 1 g elsewhere |

The parts cover about half of both sides in versions B to F.

**Where the space goes.** The processors are not the problem. Cable plugs, resistors and capacitors, voltage converters and the GNSS receiver take most of it. Version C gets smaller through these changes:

- Resistors and capacitors of 0.6 × 0.3 mm (size 0201) instead of larger ones. JLCPCB [places them](https://jlcpcb.com/capabilities/pcb-assembly-capabilities).
- Memory chips of 4 × 4 mm instead of 6 × 8 mm. Two chips of 16 MB hold about 40 minutes of flight log at 6 kB/s, so logging becomes coarser.
- Fewer plugs: one board needs no cable between computer and supervisor. Everything outside the board still plugs in, so nobody has to solder.
- Smaller converters, and pads for a test clamp instead of separate test points.

**What stays.** The supervisor keeps its own processor and its own power supply on its own part of the board, so a software crash cannot take manual control away. A short circuit or broken board now can. The cable between the boards disappears as a weak point.

**What the comparison leaves out.** An [E-flite unit](https://www.towerhobbies.com/product/receiver-brushless-esc-unit-with-as3x-and-safe-umx-cessna-182/EFLU5864.html) of 35 × 25 mm and 6 g contains a receiver, stabiliser and motor controller. Ours keeps receiver and motor controller separate, but adds satellite navigation, vision, logging and an independent supervisor.

**Parts that do not work out**

- The [u-blox MIA-M10Q](https://www.u-blox.com/en/product/mia-m10-series) would save about 75 mm², but u-blox lists it as no longer available. The MAX-M10S stays.
- The STM32N6 in its [6 × 6 mm package](https://www.st.com/en/microcontrollers-microprocessors/stm32n657a0.html) needs laser-drilled holes. The 8 × 8 mm one avoids them for 2 mm of extra board length. In October 2026 DigiKey had [none in stock](https://www.digikey.com/en/products/detail/stmicroelectronics/STM32N657Z0H3Q/25935643) and expected new ones in January 2027.

### What it does for the aircraft

Smaller boards make the aircraft lighter, not smaller. The wing has to carry battery, motor and foam as well.

| Aircraft | Mass | Cruise and stall speed | Flight time with vision |
| --- | --- | --- | --- |
| 50 cm, version A | 81 g | 6.2 and 5.0 m/s | 44 to 66 min |
| 50 cm, version C | 77 g | 6.1 and 4.9 m/s | 46 to 68 min |
| 60 cm, version C | 83 g | 5.8 and 4.6 m/s | 47 to 70 min |
| 40 cm, version C | 71 g | 6.8 and 5.5 m/s | 44 to 66 min |

At 60 cm the aircraft flies more slowly and is easier to see. The space gained matters more than the 3 g: the pod can be 30 mm shorter, or the balance easier to reach.

## A Volantex Ranger 600 as the body

**Stefan's idea works for the compact board, with one lithium cell instead of two.** A stripped [Ranger 600](https://www.skyraccoon.com/aircraft/Volantex-RC_Ranger-600-Stunt_761-2) replaces a custom wing, tail and pod, and it can be bought as [spare parts](https://wheelspinmodels.co.uk/c/volantex-v7612s-ranger-600mm-stunt-edition-2973/?cs=%7B1:%5B474%5D%7D): about £14 for the fuselage and £14 for wing and tail.

| | As sold | One cell, version C | Two cells, version C |
| --- | --- | --- | --- |
| Battery | 400 mAh | 1100 mAh, 22 g | 450 mAh, 26 g |
| Mass | 60 g | 79 g | 84 g |
| Cruise and stall speed | 5.4 and 4.3 m/s | 6.2 and 5.0 m/s | 6.4 and 5.1 m/s |
| Flight time with vision | | 44 to 68 min | 37 to 58 min |

The maker lists 600 mm span, 60 g, a 65 mm propeller and three small servos. The 34 g for the empty shell and the wing chord of 90 mm are guesses, so these figures are rougher than those of our own design.

- **Two cells bring nothing here.** Climbing takes 7 to 11 W, or about 3 A from one cell. Two small cells store less energy per gram and need an extra converter. They would only help to power board 1, which needs 5 V.
- **It flies a third heavier than designed.** The estimated stall speed rises by about 15%, and nobody has tested the foam at that weight.
- **The propeller sits behind the pod.** The space there probably limits it to about 65 mm, which costs roughly 10% efficiency against our 100 mm propeller. It does stay clear of the camera and of the ground.
- **The space inside is unknown.** No seller publishes it. The battery that comes with it is 38 × 19 × 7 mm; ours is 56 × 26 × 8 mm, and the board is 22 mm wide. Measure this first.
- **It cannot replace the EasyStar 3.** Board 1 is 36 mm wide, and boards 2 and 3 have to fit as well.

## The battery

A smaller battery makes the aircraft lighter, but hardly smaller: the wing sets the size.

| Battery | Total mass | Cruise | Flight time with vision | Verdict |
| --- | --- | --- | --- | --- |
| 1100 mAh lithium polymer, 22 g | 81 g | 6.2 m/s | 44 to 66 min | **Chosen** |
| 18650 cell, 48 g | 110 g | 7.3 m/s | 109 to 174 min | As long as the 80 cm version, but faster and heavier |

The light battery fits a small aircraft better: it flies and lands more slowly, so mistakes break less. The 18650 would only make sense if endurance mattered more, and it needs another pod, because the balance changes.

## Order of work

1. Boards 1, 2 and 3, tested in the EasyStar 3. Boards 2 and 3 already use the chips meant for this glider.
2. Then these two compact boards.
3. The 50 cm airframe, after its motor and propeller have been measured on the bench.

Going straight to the compact boards would save a round, but six layers with hidden contacts leave no room to measure or repair. A mistake then costs a complete new order.

## Not settled

- **Motor and propeller.** The design needs about 0.75 N of static thrust from a single cell at 7 to 10 W. A [3 g motor with a 3-inch propeller](https://www.hs-alfa.com/menew/motor/burasires/ds%20HK-AP03%207000kv.htm) gives 0.43 N, so it takes a larger one within the 8 g.
- **GNSS antenna.** Small antennas receive worse without a few centimetres of metal below them. It may have to go in the wing, away from the computer.
- **Wing mass.** 17 g is a target for the foam cutter, not a quote.
- **Heat.** Two processors in a closed pod need a small air inlet.

## Fly it

In the [simulator](../simulator/README.md), this glider is the default. Press P for the EasyStar 3, the test aircraft. The calculations are in [sizing.py](../sizing/sizing.py), [layout_50cm.py](../sizing/layout_50cm.py) and [compact_boards.py](../sizing/compact_boards.py).
