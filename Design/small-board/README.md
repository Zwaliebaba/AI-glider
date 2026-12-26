# The small board: a study

26 December 2026 · Stefan

**Every part fits on 35 × 22 mm.** **Whether all connections fit too is still open:** a routing program drew about 80% of them, on six layers and on eight. This board is for the Ranger 600 and will not be ordered yet. We designed it now to see what the [test board](../board2-flight-vision/README.md) must try out first. **It is also the first of our boards that flies**, because there is no test aircraft any more.

![Trial placement of all parts on both sides](placement.png)

- [schematic.pdf](schematic.pdf): the drawing, one A1 page. [parts.csv](parts.csv): the 179 parts. Resistors and capacitors have no order number yet
- `small-board.kicad_pro`: the same for KiCad 10. It uses the parts library of board 2
- `small-board.kicad_pcb`: the trial placement, without tracks

## Does it fit?

| | Result |
| --- | --- |
| Side A, processors | 57% covered by parts |
| Side B, plugs | 54% covered |
| Thickness with parts | About 8 mm, before cables and hoses |
| Connections drawn by a routing program | 80% of 526 on six layers, 81% on eight |

- **Plugs take more than we had estimated.** They fill about a third of side B, because every plug also needs solder tabs and room for the hand.
- **More layers barely help, so the holes are the bottleneck.** An ordinary hole goes through all layers, and JLCPCB wants [0.2 mm](https://jlcpcb.com/capabilities/Capabilities) between it and other copper. Between two contacts of the vision chip no track fits past such holes. A first attempt that ignored this rule reached 89% at best.
- **What would solve it:** a better arrangement by hand, laser-drilled holes that go through one layer only, which JLCPCB offers at a higher price, or a few millimetres more board. The program stopped after two to three rounds and worked with a rough arrangement, so 80% is not the limit. We choose once we know the space in the Ranger 600.
- **This is not a layout.** A script put the small parts close to the pins they serve. The supply tracks are still far too thin, and nobody has looked at heat, noise near the GNSS receiver or the camera signals.
- The final outline follows from the space inside the Ranger 600.

## How it differs from the test board

This compares with the test board as drawn now. The [proposal](../board2-flight-vision/README.md#proposal-a-large-copy-of-the-small-board) to make the test board a large copy of this one removes most of these differences.

| | Small board | Test board | What we do about it |
| --- | --- | --- | --- |
| Supply | One lithium cell, 3.3 to 4.35 V | 5 V from the motor controller | New circuit that the test board cannot try. See below |
| Voltage of the flight computer | 3.0 V; sensors 2.8 V | 3.3 V | Within the range of every chip |
| Supervisor | On the same board, same pins as board 1 | Board 1 | The software of board 1 runs unchanged except for its voltage limits |
| Flight processor | STM32H743 with 100 contacts | The same chip with 144 | Every shared signal is on the same pin, checked by a script |
| Vision processor | 8 × 8 mm, contacts 0.5 mm apart | 12 × 12 mm, 0.8 mm apart | Same pins. **The finer contacts first appear here** |
| Program memory for vision | 16 MB, four data lines | 64 MB, eight data lines | Test board runs at the lower speed as a trial |
| Flight log | Chip of 16 MB, no card | The same chip, and a card | Tested there |
| Pictures for training | None, no card | Card | Recorded on the ground. In flight about 100 pictures of 320 × 320 points would fit in the spare part of the program memory; not tried |
| Camera | 14-pin cable, camera board gets the cell's voltage | The same cable and camera board, 3.3 V | Tested there, except for the voltage |
| Airspeed | SDP31 with an adapter for hoses | The same, and a plug for the larger SDP810 | Tested there |
| Finish | No nickel, because of the compass | The same | Tested there |
| Resistors and capacitors | 0.6 × 0.3 mm | 1.0 × 0.5 mm | First appear here |
| Programming | One 21-pin cable for all three processors | Three plugs | Needs a small adapter on the bench |

## One cell instead of 5 V

1. **The supervisor hangs directly on the cell**, before everything else, with its own regulator and a small reserve for dips.
2. The flight computer and the vision computer each have a current limiter. A short in either leaves the supervisor, the servos and the receiver their supply.
3. The converter for the flight computer simply passes the cell's voltage on when that drops near 3 V, so the processor does not suddenly stop.
4. The receiver gets 5 V from a small converter. If that part fails, radio control is lost, and the flight computer flies home.
5. The servos run on the cell. **The board has no protection against a reversed battery.** The plug fits only one way, but a wrongly made cable would destroy everything.

The motor pulls about 5 A from the same cell. How far its voltage dips then is the largest unknown of this board, and the test board as drawn now cannot show it. The proposed large copy of this board would. Otherwise we order a separate strip with only this supply circuit, in the same panel as the test board. Nothing of either is drawn yet.

## Program memory with four lines

Memory with eight data lines exists only in a package of 6 × 8 mm. The four-line chip measures 6 × 5 mm. The network ST measured needs [893 kB of weights](https://huggingface.co/STMicroelectronics/deeplab_v3). At four lines reading them takes about 14 ms, against 41 ms for the whole calculation, and the vision chip can probably do both at once. If the trial on the test board shows otherwise, the larger chip replaces it here.

## Checked, and not checked

- KiCad's electrical check reports nothing. The pins of all 179 parts match their footprints.
- A script compared the processors with the test board: 35 signals of the flight processor and 20 of the vision processor are on the same pins.
- KiCad's board check finds no contacts too close together. It does report parts whose safety margins overlap. Those margins are wide, and we kept 0.2 mm between parts.
- ST gives no contact size for this package. We chose 0.28 mm, which suits its solder balls.
- **The seller of the flight processor in this package is mostly LCSC**, with [1,395 in stock](https://www.lcsc.com/product-detail/C964146.html) in November. Mouser and Newark had none. The STM32H743AII6 is the alternative, with finer contacts.
