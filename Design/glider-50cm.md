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

## The battery

A smaller battery makes the aircraft lighter, but hardly smaller: the wing sets the size.

| Battery | Total mass | Cruise | Flight time with vision | Verdict |
| --- | --- | --- | --- | --- |
| 1100 mAh lithium polymer, 22 g | 81 g | 6.2 m/s | 44 to 66 min | **Chosen** |
| 18650 cell, 48 g | 110 g | 7.3 m/s | 109 to 174 min | As long as the 80 cm version, but faster and heavier |

The light battery fits a small aircraft better: it flies and lands more slowly, so mistakes break less. The 18650 would only make sense if endurance mattered more, and it needs another pod, because the balance changes.

## Order of work

1. Boards 1, 2 and 3, tested in the bought aircraft. Boards 2 and 3 already use the chips meant for this glider.
2. Then these two compact boards.
3. The 50 cm airframe, after its motor and propeller have been measured on the bench.

Going straight to the compact boards would save a round, but six layers with hidden contacts leave no room to measure or repair. A mistake then costs a complete new order.

## Not settled

- **Motor and propeller.** The design needs about 0.75 N of static thrust from a single cell at 7 to 10 W. A [3 g motor with a 3-inch propeller](https://www.hs-alfa.com/menew/motor/burasires/ds%20HK-AP03%207000kv.htm) gives 0.43 N, so it takes a larger one within the 8 g.
- **GNSS antenna.** Small antennas receive worse without a few centimetres of metal below them. It may have to go in the wing, away from the computer.
- **Wing mass.** 17 g is a target for the foam cutter, not a quote.
- **Heat.** Two processors in a closed pod need a small air inlet.

## Fly it

In the [simulator](../simulator/README.md), this glider is the default. Press P for the 80 cm one, which resembles the test aircraft we plan to buy. The calculations are in [sizing.py](../sizing/sizing.py) and [layout_50cm.py](../sizing/layout_50cm.py).
