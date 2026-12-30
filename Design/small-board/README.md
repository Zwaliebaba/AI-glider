# The small board: a study

30 December 2026 · Stefan

**The back board can be made with ordinary drilled holes, if it becomes 10 mm longer: 45 × 22 mm.** Stefan wants to stay within JLCPCB's regular process (30 December 2026), so laser-drilled holes are out. In trials all 558 connections fit, with wide supplies and matched camera lines. That is a proof that it can be done, not a finished layout. This board is for the Ranger 600 and will not be ordered yet. We designed it now to see what the [test board](../board2-flight-vision/README.md) must try out first. **It is also the first of our boards that flies**, because there is no test aircraft any more.

![Trial placement of all parts on both sides, 45 × 22 mm](placement-45.png)

**Stefan chose on 29 December: [a front and a back board](split.md).** Camera, airspeed sensor and compass go on a [front board](../board2-flight-vision/README.md#front-board) in the nose. This page describes the back board, with everything else.

**Corrected on 29 December after a review.** The circuit grew from 176 to 195 parts, mostly to switch the vision half off in the right order. That adds roughly 0.1 g, estimated.

- [schematic.pdf](schematic.pdf): the drawing, one A1 page. [parts.csv](parts.csv): the 195 parts. Resistors and capacitors have no order number yet
- `small-board.kicad_pro`: the same for KiCad 10. It uses the parts library of board 2
- `small-board.kicad_pcb`: the older trial placement on 35 × 22 mm ([picture](placement.png)), without tracks

## Does it fit?

Trials of 30 December 2026 with our own routing program. Six layers, holes through the whole board, 0.8 mm thick. Supplies are 0.2 or 0.3 mm wide except close to a contact, all other tracks and distances are 0.1 mm.

| Length (22 mm wide) | Hole / copper ring | Connections left open, per arrangement of the parts |
| --- | --- | --- |
| 35 mm | 0.10 / 0.20 mm | 1, 1, 2, 3 |
| 40 mm | 0.10 / 0.20 mm | 0, 0 |
| **45 mm** | 0.10 / 0.20 mm | 0, 0, 0, 0 |
| **45 mm** | **0.15 / 0.25 mm** | **0, 0, 0, 0**, 1, 1 |
| 45 mm | 0.20 / 0.30 mm | 0, 0, and 1 to 9 in ten others |
| 45 mm | 0.30 / 0.45 mm | 5, 6 |

- **What made the difference was the place of the small parts, not only the length.** A hole under a contact of a processor comes out on the other side. If a small part has a contact there, that hole is blocked. The placement script now keeps those spots free. Earlier trials did not, and that is why neither length nor layers seemed to help.
- **The extra 10 mm gives slack.** At 35 mm only the corner around the supervisor still fails, so even that size may be possible by hand. The parts then cover about 60% of side A instead of 48%.
- **JLCPCB's regular process allows this.** Its [list](https://jlcpcb.com/capabilities/pcb-capabilities) gives 0.15 mm holes in 0.25 mm of copper, 0.2 mm from hole to other copper, and 0.09 mm for tracks and distances. It also gives 0.1 mm holes in 0.2 mm, on boards up to 1 mm thick. Holes inside contacts, filled and plated over, are [free from six layers up](https://jlcpcb.com/news/free-via-in-pad).
- **Small holes cost extra, but no separate process.** JLCPCB charges more for holes below 0.3 mm and gives no amount without a quote. One designer paid about [$37 extra](https://github.com/Mechanix97/DS2000-PCB/pull/40) for five four-layer boards with 0.2 mm holes.
- KiCad's rule check, set to these limits, finds no short, no wrong distance and nothing open in all four 0.10 mm results and the two of 0.15 mm we checked. In the two 0.20 mm results that were complete, the two lines of a camera pair pass each other's hole at 0.19 mm instead of 0.20 mm. That has to be moved by hand.
- **Camera lines:** both pairs run on side B only, about 10 mm long. The two lines of a pair differ in length by 0.4 mm at most in the 0.15 mm results that KiCad checked.
- **Supplies:** tracks alone are too thin, with up to 0.2 ohm from the cell to the flight computer. With the free room filled with copper that drops to about 0.01 ohm. The 3.0 V supply stays weak on six layers, 0.08 to 0.13 ohm. **Eight layers** solve that: the same tracks with two extra layers for supplies give about 0.02 ohm. All of this is calculated.
- **Weight:** 10 mm more adds about 0.5 g, estimated.
- **Not looked at:** heat, noise near the GNSS receiver, and where the plugs are easiest to reach. A script put the small parts close to the pins they serve.
- The final outline follows from the space inside the Ranger 600.

## For the final layout

This waits for the [measurements of the Ranger 600](../measurements.md) and for board 2.

- **First the difficult parts, by hand:** the contacts of both large chips and of the cable plug, wide supplies, the converters, the camera lines and the antenna line. Ask JLCPCB for the layer build before that, and get the price of six and of eight layers from its order page. Keep contacts of small parts away from the spots behind a processor's contacts.
- **Move the GNSS antenna plug J7.** It now lies opposite a converter. Keep receiver, plug and antenna line together at one edge, away from everything that switches.
- **The programmer plug J9 is no longer made.** Bare contacts for an adapter on the bench could replace it. That also saves room, weight and the finest contacts on side B. Board 2 can try such an adapter.
- **Choose exact resistors and capacitors.** Small capacitors lose much of their value under voltage: the 10 µF of 1.0 × 0.5 mm on board 2 keeps about 45% at 3.0 V and 30% at 4.35 V. Repeat the dip and switch-off tests on board 2 with the parts of this board.
- **If room is short,** the program memory also exists in 4 × 4 mm instead of 6 × 5 mm.
- **Heat:** copper and holes from the vision chip to the ground layers, and air through the shell.
- **Weigh it.** Make a new list of masses from the real parts and layers, with cables and hose adapter, and weigh the first board with and without cables.

## How it differs from the test board

**The [test board](../board2-flight-vision/README.md) is a large copy of this one.** Stefan chose that on 26 December 2026. All 195 parts and their connections are the same, and a script compares them. What remains different:

| | Small board | Test board |
| --- | --- | --- |
| Size | 45 × 22 mm proposed, both sides | About 100 × 80 mm |
| Resistors and capacitors | 0.6 × 0.3 mm | 1.0 × 0.5 mm |
| Supply | Direct | A jumper for each processor |
| Flight log | Chip of 16 MB | The same chip, and a card |
| Pictures for training | About 100 of 320 × 320 points would fit in the spare part of the program memory; not tried | Sent to the card over the serial link |
| Programming | One 21-pin cable for all three processors, with a small adapter on the bench | The same cable, and three plugs |
| USB, test plug, measuring points | None | Yes |

**So these are new only here:** the layout itself, the smallest resistors and capacitors, the heat of three processors close together, and GNSS beside the converters.

## One cell instead of 5 V

1. **The supervisor hangs directly on the cell**, before everything else, with its own regulator and a small reserve for dips.
2. The flight computer and the vision computer each have a current limiter. A short in either leaves the supervisor, the servos and the receiver their supply.
3. The converter for the flight computer simply passes the cell's voltage on when that drops near 3 V, so the processor does not suddenly stop.
4. The receiver gets 5 V from a small converter that limits its own current in a short. If that part fails, radio control is lost, and the flight computer flies home.
5. The servos run on the cell. **The board has no protection against a reversed battery.** The plug fits only one way, but a wrongly made cable would destroy everything.

The motor pulls about 5 A from the same cell. How far its voltage dips then is the largest unknown of this board. The test board measures it with the real motor and battery.

## Program memory with four lines

Memory with eight data lines exists only in a package of 6 × 8 mm. The four-line chip measures 6 × 5 mm. The network ST measured needs [893 kB of weights](https://huggingface.co/STMicroelectronics/deeplab_v3). At four lines reading them takes about 14 ms, against 41 ms for the whole calculation, and the vision chip can probably do both at once. The test board has the same chip and will show it. If it is too slow, the larger chip replaces it on both.

## Checked, and not checked

- KiCad's electrical check reports nothing. The pins of all 195 parts match their footprints.
- A script compared all 195 parts and 832 pins with the test board. Only its jumpers, USB supply and bench signals differ.
- KiCad's board check finds no contacts too close together. It does report parts whose safety margins overlap. Those margins are wide, and we kept 0.2 mm between parts.
- ST gives no contact size for this package. We chose 0.28 mm, which suits its solder balls.
- **The seller of the flight processor in this package is mostly LCSC**, where the stock fell from 1,395 in November to [21 on 12 December](https://www.lcsc.com/product-detail/C964146.html) 2026. The STM32H753VIH6 has the same package. The STM32H743AII6 is the alternative, with finer contacts.
