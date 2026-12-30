# Board 2: large copy of the small board

30 December 2026 · Stefan

**This board carries the complete circuit of the [35 × 22 mm board](../small-board/README.md), with room to measure and repair.** Supervisor, flight computer and vision run from one lithium cell, as in the Ranger 600. It stays on the bench and on the bicycle, and does not fly. Stefan chose this on 26 December 2026, after dropping the test aircraft: whatever this board does not try is otherwise first tried in the air.

**New on 29 December: a front board.** Stefan chose to put camera, airspeed sensor and compass on a small board in the nose. The GPS receiver stays on the main board. The reasons are in [One board or two](../small-board/split.md).

**Corrected on 29 and 30 December after two reviews.** The first found wrong connections in the drawings. The second checked the corrected drawings and found none, but the camera's supplies could still go off in the wrong order. That changed the front board, which is now **revision 3**. What remains is in [before ordering](#before-ordering), [order of testing](#order-of-testing) and [software still to write](#software-still-to-write).

**Schematic and layout are drawn: [schematic](schematic.pdf), [parts](parts.csv) and [layout](layout.pdf).** The [front board](#front-board) with camera, airspeed sensor and compass has its own [schematic](front-board.pdf), [parts](front-parts.csv) and [layout](front-layout.pdf). **Not ready to order:** first the camera and the network must run on the Nucleo board. Power values are estimates.

![The shared circuit, and what connects to it](blocks.png)

## What it tries for the small board

| | Here | On the small board |
| --- | --- | --- |
| Circuit | 195 parts, and the front board | The same 195 parts, checked by a script |
| Loose cable to the nose | **Tried here:** pull it while everything runs | The same cable and plugs |
| Voltage dips of one cell when the motor runs | **Measured here, with the real motor and battery** | The same circuit |
| Finest contacts, 0.5 mm apart under the vision chip | Tried here, with room around the chip | The same |
| Program memory with four data lines | Tried here | The same |
| Resistors and capacitors | 1.0 × 0.5 mm | 0.6 × 0.3 mm |
| Extra parts for the bench | 59, and 62 measuring points | None |

**It cannot show** whether all connections fit on 35 × 22 mm, how warm three processors get in a closed shell, or whether GNSS works so close to the converters.

**The price:** more is new at once, so a fault is harder to find, and a second version stays likely. That is why each processor can be switched on alone, and board 1 remains a supervisor that works by itself.

## Only on this board

Page 3 of the schematic holds everything the small board does not have:

| | Purpose |
| --- | --- |
| Terminal for a bench supply, 3.3 to 4.35 V | A transistor blocks a supply connected the wrong way round. **It does not protect against too high a voltage**, so set the supply before connecting it. Use the terminal or the battery, never both |
| Three jumpers | Switch each processor off, or put a meter in its supply. The vision jumper stays out until the rest works |
| Fast measurement of the cell's voltage | The flight processor records dips itself, so an oscilloscope is useful but not required |
| USB | Simulated sensor values from the PC, stage 4. It does not power the board |
| Memory card | Long flight logs, and pictures for training |
| Test plug | A second Nucleo imitates the sensors on separate pins, so the real ones stay connected |
| Three programmer plugs | One per processor, same type as on board 1. The one for vision works at 1.8 V, which the [STLINK-V3MINIE](https://www.st.com/en/development-tools/stlink-v3minie.html) supports. The 21-pin cable of the small board is also there, to try it with its adapter |
| Ordinary plugs | For normal servos, the receiver and a motor controller, beside the small ones |
| Plug for an SDP810 | Airspeed sensor with hose connections, to compare with the small one. Its contacts have the same order as the sensor. Works with and without the front board |
| Fourth jumper | Starts the vision chip without its program, to load the first software |

**Pictures reach the memory card after all.** This version of the vision chip has no connection for a card, but it can send pictures over the serial link to the flight processor, which writes them to its card. At 2 million bits per second that is about two pictures of 320 × 320 points per second. That is enough to collect training pictures outdoors without a laptop, but not to record film. The software for it is not written yet.

Two small differences remain in the shared circuit: the jumpers, and a separate 3.3 V supply for the USB part of the flight processor. A small chip switches that supply on last and off first. On the cell's voltage there are only two extra capacitors of 1 µF, which the current limiters need behind the jumpers. Larger ones would hide the dips.

## Chips

| Function | Part | Stock seen in 2026 |
| --- | --- | --- |
| Supervisor | STM32G0B1KBU6, the processor of board 1 in a smaller package | [45 at LCSC](https://www.lcsc.com/product-detail/C5159549.html); [511 at Mouser](https://www.findchips.com/search/STM32G0B1KBU6) of the N version, not compared |
| Flight processor | STM32H743VIH6, 100 contacts | **[21 at LCSC](https://www.lcsc.com/product-detail/C964146.html) on 12 December**, 1,395 in November; [200 at Newark, 15 at Mouser](https://www.findchips.com/search/stm32h743vih) in October |
| Vision processor | STM32N657Z0H3Q, 8 × 8 mm | 1,058 at Mouser earlier; [1,560 expected at DigiKey](https://www.digikey.com/en/products/detail/stmicroelectronics/STM32N657Z0H3Q/25935643) on 7 January |
| Inertial sensor | ST LSM6DSV16X | [20,530 at Newark, 11,017 at Mouser](https://www.findchips.com/search/LSM6DSV16X) |
| Barometer | Bosch BMP581 | [55,518 at Mouser](https://www.findchips.com/search/BMP581) |
| Compass, on the front board | Bosch BMM350, runs on 1.8 V | [2,624 at LCSC](https://www.lcsc.com/product-detail/C17225907.html) |
| GNSS receiver | u-blox MAX-M10S, antenna on a cable | [1,107 at LCSC](https://www.lcsc.com/product-detail/C4153167.html) |
| Log chip | 16 MB, GigaDevice GD25Q128EQIGR | [4,420 at Mouser](https://www.findchips.com/search/GD25Q128) |
| Airspeed sensor, on the front board | Sensirion SDP31 | [85 at Mouser](https://www.findchips.com/search/SDP31), seen in October |
| Program memory for vision | 16 MB with four data lines, GigaDevice GD25LQ128EWIGR | [4,887 at LCSC](https://www.lcsc.com/product-detail/C2928889.html) |
| Camera | ST VD55G0, 644 × 604 pixels, 63° across, module CAM-5G0-079CLR | [16 at DigiKey](https://www.digikey.com/en/products/detail/stmicroelectronics/CAM-5G0-079CLR/24737792), [37 at Farnell](https://jp.farnell.com/en-JP/stmicroelectronics/cam-5g0-079clr/promodule-79deg-fov-lens-image/dp/4538917) |

- **The flight processor is the part to watch.** Its stock at LCSC fell from 1,395 to 21 in a few weeks. The STM32H753VIH6 has the same package and could take its place without a new layout; we compare the pins before choosing it.
- **The usual inertial sensors for flight controllers are sold out**, such as the [ICM-45686](https://www.findchips.com/search/ICM-45686) and ICM-42688-P.
- Stock changes daily. We checked the parts that decide the layout on 27 December, partly from saved pages, and check everything once more before ordering.

### STM32N6 or Alif Ensemble E3

**We stay with the STM32N6.** This comparison was planned before the vision board.

| | STM32N6 | Alif Ensemble E3 |
| --- | --- | --- |
| Neural processor | 600 billion operations per second | [204 + 46 billion](https://www.mouser.com/datasheet/3/6062/1/Alif_E3_Datasheet_v2.12.pdf), in two units |
| Our kind of network, 320 × 320 pixels | [41 ms, measured by ST](https://huggingface.co/STMicroelectronics/deeplab_v3) | Roughly 100 ms, scaled from the numbers above |
| Pictures per second; we want 20 | 24 | about 10 |
| Contacts | 0.5 mm apart, or 0.8 mm in larger packages | 0.5 mm apart |
| Stock | Good | [None at Mouser](https://www.findchips.com/search/AE302F80F55D5) in September |
| Extra memory chip | Needed | Not needed |
| Power | Higher | Two to three times less per picture, [measured on the larger E7](https://arxiv.org/pdf/2611.03392) |

The E3 would give the Ranger longer flights. But it is probably too slow for our network as planned, hard to buy, and would bring a second set of tools. Analog Devices [took over Alif](https://www.analog.com/en/newsroom/press-releases/2026/11-3-2026-ad-completes-acquisition-of-alif-semiconductor.html) on 3 November 2026 and does not say in that notice what happens to the product line.

## Power

Everything hangs on one cell of 3.3 to 4.35 V.

| Part | Supply | What happens at a fault |
| --- | --- | --- |
| Supervisor | Straight from the cell, with its own regulator and a small reserve for dips | Works without the other two |
| Servos | Straight from the cell | |
| Receiver | 5 V from a small converter, about 0.3 A at 3.3 V | A short takes at most a fraction of an ampere from the cell, so the others keep working. If the converter fails, radio control is lost |
| Flight computer | Behind a current limiter, 0.79 to 0.95 A | The limiter tries again by itself, see below |
| Airspeed sensor and compass | Straight from the cell, with a regulator of their own | A short in the cable takes at most 0.87 A from the cell and does not touch the flight computer. The flight processor can switch them off and on |
| Vision and camera | Behind a second limiter, 1.09 to 1.25 A, switched by the flight processor | Stays off until the flight processor switches it on again |

- **The vision limiter is higher than in the first drawing of the small board**, which allowed 0.91 to 1.08 A. At 3.3 V vision takes an estimated 0.92 A at its peak, so it could have switched itself off with a nearly empty battery. Both boards have the new value.
- The core of the vision chip takes about [1.5 W at worst](https://www.st.com/resource/en/application_note/an6000-how-to-build-the-discrete-power-supply-for-stm32n6-mcus-stmicroelectronics.pdf). That needs copper under the chip to spread the heat.
- **The vision chip allows at most 1.89 V.** For the camera at full speed it needs at least 1.746 V. The 1.8 V converter is therefore set with precise resistors: 1.762 to 1.838 V with the tolerance of all parts.
- **At switch-off there is an order too:** first the camera and the core, then the 1.8 V that the chip started with. The software does this normally. When the cell suddenly drops below about 2.7 V, or the limiter switches off, a small circuit does it: it empties the two converters, and small reserves keep the first 1.8 V and the camera alive for some milliseconds. The camera wants at least 1 ms between its 2.8 V and its other supplies; by calculation it gets more than 2 ms, also with weak capacitors and a cell that has already sagged to 2.7 V. For the vision chip the order is enough, and its first 1.8 V lasts at least 0.3 ms longer than the rest. Measure both on this board.
- **Dips below about 2.7 V restart vision,** even very short ones, because that circuit reacts within 0.1 ms. Vision is then away for more than a second. Count this during the motor tests.
- **The flight computer's limiter tries again by itself, on purpose.** A review suggested one that stays off after a short. That would end the autopilot for the rest of the flight after a single dip: its switch is wired to the cell, so only unplugging the battery would reset it. The price is at most 0.95 A from the cell and a hot limiter as long as a short lasts. A free pin of the supervisor could switch it later.
- If the vision limiter switches off during a dip, the flight software must switch it on again.
- **To restart vision, switch its supply off for at least a second.** The program memory has no reset, so a reset of the vision chip alone may not be enough.
- The vision chip is strict about the order. A small regulator first makes 1.8 V. Only when the chip asks for it does the main 1.8 V start. This follows [ST's guide](https://www.st.com/resource/en/application_note/an5967-getting-started-with-hardware-development-for-stm32n6-mcus-stmicroelectronics.pdf).

## Pins

[pins.csv](pins.csv) lists all 91 signal pins of the three processors. [check_pins.py](check_pins.py) confirmed that each pin exists, is used once and supports its function. Pins marked "test board only" stay free on the small board.

- **Inertial sensor:** its own fast connection, with a signal when a reading is ready.
- **Airspeed and compass** share a bus on the front board. **The barometer** has its own, so a fault in the nose cannot silence it. Pin PD7 switches the two front sensors off and on, which restarts one that hangs.
- **Supervisor to flight processor:** serial at 420,000 baud on PA2 and PA3, as the supervisor software already expects.
- **Flight processor to vision:** serial, plus a common time pulse, so that each picture can be matched with bank and pitch. Two small chips translate between 3.0 V and 1.8 V, and keep an unpowered vision chip from loading the flight processor.

## Front board

This board of 17 × 29 mm goes in the nose. The [camera module](https://www.st.com/resource/en/data_brief/cam-55g0.pdf) is under 12 mm long, plugs straight onto its front and must look out of the nose. On the back are the camera's supplies and clock, the airspeed sensor, the compass and the plug for the cable.

![Both sides of the front board](front-board.png)

- **One flat cable with 20 contacts** connects it, 152 mm long. With 200 mm the picture lines would exceed the [203 mm that ST allows](https://www.st.com/resource/en/application_note/an5967-getting-started-with-hardware-development-for-stm32n6-mcus-stmicroelectronics.pdf) in total. The [order of the contacts](../small-board/split.md#the-cable) is the same as in the Ranger 600.
- **The upper edge holds two screw holes, for the bench.** Without them the board as drawn can be about 17 × 26 mm. The version for the glider has no holes and smaller parts: [17 × 22 mm works in a trial](../small-board/front-board.md).
- **Use brass or plastic screws.** Steel ones would sit 6 mm from the compass and disturb it.
- **If the cable is pulled out, the board switches the camera off by itself:** 2.8 V first, the other supplies more than 2 ms later. Revision 2 did that in the wrong order, because nothing at the back can help once the cable is out. Revision 3 has a larger reserve of three capacitors of 47 µF, and resistors that then stop the camera and its 2.8 V at once.
- **The software for it** is not written yet: see [below](#software-still-to-write).

We order it together with board 2, so it costs no extra round, and it can fly later.

**Ordered on 26 December:** four camera modules CAM-5G0-079CLR, one to fly, one for the desk and two spares.

## Files and checks

| File | Contents |
| --- | --- |
| [schematic.pdf](schematic.pdf) | Page 2 the shared circuit, A1; page 3 the bench parts, A2 |
| [parts.csv](parts.csv) | Every part with its order number |
| [front-board.pdf](front-board.pdf), [front-parts.csv](front-parts.csv) | The same for the front board |
| [layout.pdf](layout.pdf), [front-layout.pdf](front-layout.pdf) | Parts, print and copper layers |
| [directions.csv](directions.csv), [check_directions.py](check_directions.py) | Direction of every part that can be turned, and the script that checks its mark |
| `board2.*`, `front-board.*`, `*.kicad_sch` | The same drawings for KiCad 10 |
| `AI_Glider.kicad_sym`, `AI_Glider.pretty` | Parts that KiCad's own library lacks |

**Checked:** KiCad's electrical check reports no errors or warnings on any of the three schematics. Scripts compared all processor pins with [pins.csv](pins.csv), the pins of every part with its footprint, and the shared circuit with the small board: only the jumpers, the USB supply and the pins for bench signals differ. An independent check against the makers' data sheets found five faults, among them open pins on the program memory and 3.0 V on the reset of the vision chip. All five are corrected in these drawings. Two more reviews followed, on 29 and 30 December. The last one compared the corrected layouts with the data sheets and found no wrong connection. Revision 3 of the front board came after it: its connections were compared with the schematic by script, but nobody else has checked it. That still does not prove that the circuit works: only the real board does.

**Look at these first:**

- **Page 2, block A.** The supervisor decides what still works after a fault.
- **Page 3, block A.** Bench supply and jumpers: the place where a wrong connection does most damage.
- **Symbols and footprints we drew ourselves:** four sensors, the vision chip, the memories, the current limiters, the translators and the camera plug. We compared the sensors, the vision chip and the camera plug with the makers' drawings. The other symbols rest on the text of the data sheets.

## Rules for the layout, from the makers

- **No gold finish with nickel (ENIG).** Bosch [forbids it for the compass](https://www.bosch-sensortec.com/media/boschsensortec/downloads/handling_soldering_mounting_instructions/bst-bmm350-hs000.pdf), because nickel is magnetic. Board 1 has this finish. JLCPCB offers one other finish for six layers, [bare copper with a protective film (OSP)](https://jlcpcb.com/news/jlcpcb-6-layer-pcb-osp-finish). It must be soldered soon after production and stands only a few solder runs. For chips with solder balls, JLCPCB makes [contacts up to 0.25 mm only with gold](https://jlcpcb.com/capabilities/Capabilities), so those of the compass are 0.27 mm.
- **The camera module fits both ways round.** Turned, it puts 2.8 V on ground. The print therefore shows on which side the camera head goes.
- **Barometer:** no solder mask, copper or holes under it.
- **Vision chip at top speed:** its internal converter delivers the 0.89 V for 800 MHz, and 1,000 MHz in the neural processor, at up to 2.2 A ([data sheet](https://www.st.com/resource/en/datasheet/stm32n657i0.pdf), table 29). No external converter is needed.

## Layout

![Board 2 from above](board2-top.png)

**100 × 80 mm, six layers, all parts on one side, holes for M3 screws in the corners.** The front board is 17 × 29 mm, also with six layers: the module in front, everything else on the back. [layout.pdf](layout.pdf) and [front-layout.pdf](front-layout.pdf) show the parts and every copper layer.

| Layer of board 2 | Use |
| --- | --- |
| 1, top | Parts, short connections, camera clock, antenna line |
| 2 and 5 | Ground, unbroken |
| 3 | Supplies: cell, 3.0 V, 2.8 V, 1.8 V and the core of the vision chip |
| 4 and 6 | Other connections |

- **Left vision, middle supervisor and flight computer, right the sensors and GNSS,** as far as possible from the converters. The front board, bench and USB plugs are on the lower edge, power and servos on the upper edge.
- **A routing program drew most connections, our own scripts the rest.** The four camera lines are equally long, 17.8 mm here. On the front board clock and picture are 4.8 and 6.6 mm. Their width gives about 97 ohm by calculation, with JLCPCB's layer build JLC06161H-3313, which the order must name. The camera lines, the coils of the converters and the antenna line were drawn first and by hand.
- **Holes lie inside contacts,** filled and capped. JLCPCB does that [as standard from six layers](https://jlcpcb.com/capabilities/Capabilities).
- **The flat cable needs contacts on opposite sides at its two ends:** 20 contacts, 0.5 mm apart. A cable with both on the same side reverses the order. Then nothing in front works, but every supply, every ground and every picture line meets one of its own kind.
- **Print:** every plug has its name and signals, every measuring point its name, and every part that can be turned a triangle at pin 1 or the cathode.

**Checked:** KiCad's rule check, set to JLCPCB's limits, finds no short, no wrong distance and no open connection on either board. What it still reports is intended or harmless, such as measuring points close to parts and the bare area under the barometer. By calculation the copper from the cell to the supervisor's jumper has 4.5 milliohm. From the vision limiter to its 1.8 V converter it is 83 milliohm, about 0.05 V at full load. [check_directions.py](check_directions.py) finds a mark at every part in the [direction table](directions.csv). For most parts that table still says "no" in its last column.

**Not checked:** heat, dips under load and signal quality are not calculated. Only the real board shows those.

## Before ordering

**Settle first:**

- **Direction of every part.** Compare it with the maker's drawing and complete the [direction table](directions.csv). Nobody can tell from here how JLCPCB reads the rotations in the positions file, least of all for the parts on the back. So order with its placement confirmation, and compare that preview with the printed triangles. A half turn does damage at X41, D41 to D43, U51 and U52 on the front board.
- **Contacts of the compass.** They are 0.27 mm, where Bosch asks for 0.25 mm. Get JLCPCB's written agreement, with OSP as finish.
- **The flat cable has no part number yet.** It needs 20 contacts, 0.5 mm apart, 152 mm long, with the contacts on opposite sides at the two ends, and if possible a stated impedance of 100 ohm per pair.
- **GNSS antenna.** Choose it, then check it against the supply on its cable: 47 ohm in series, always on. A passive antenna that connects this supply to ground needs that resistor left out.
- **Servos.** They must work from 3.3 to 4.35 V with a control signal of 3 V. If they allow only 4.2 V, charge the battery no further than that.
- **Stock,** the flight processor first.

**Write in the order:**

- **Front board: solder the front side with the camera plug J42 first, and the back last.** The airspeed sensor SDP31 is on the back and may go through the oven only once.
- **Front board: no washing, no-clean paste.** Keep the openings of the SDP31 closed until everything is soldered. Plug in the camera module afterwards.
- **Layer build JLC06161H-3313,** six layers, 1.6 mm, holes in contacts filled and capped. The front board with OSP, never ENIG.
- **X-ray** of the chips with hidden contacts, and an electrical test of the bare boards.

## Order of testing

1. All jumpers out, no battery. Check the direction of all parts. Measure on both boards that contacts 9 and 12 of the cable plug (2.8 V for the sensors) have **no connection with their neighbours 10 and 11 (cell)**. A bridge of solder there puts up to 4.35 V on the compass, which allows 3.6 V. Do this again with the cable plugged in, **always before vision is switched on for the first time.** Then set the bench supply to 4.0 V and a low current limit.
2. Supervisor alone: load [`supervisor_one_cell.bin`](../../supervisor/README.md#build-and-load), not the program of board 1, then receiver, servos and lights.
3. Flight computer: supplies, sensors, log and the link to the supervisor. Stage 3, the logger on foot and bicycle, can start now.
4. Vision: supplies and their order, then program memory and camera. **Record the order of the camera's supplies with an oscilloscope before you plug in a camera,** at normal switch-off, when the limiter trips, and when the cable is pulled.
5. Faults, one at a time: a full and a partial short behind each limiter, at the receiver's 5 V and in the front cable; the front cable pulled out; a stuck sensor bus; a reset of the vision chip in the middle of reading its memory. The pilot's controls must keep working each time.
6. Vision at full load for 30 minutes. Measure temperature, lost pictures with the cable bent as in the glider, and whether GNSS reception suffers. By ST's figure for a standard board, the core's 1.5 W alone heats the chip by about 55 °C.
7. The real battery and motor, stage 5: full throttle with all servos moving, also with a cold and a nearly empty battery. Measure:
   - the current of receiver and servos through the battery plug, 3 A at most. The motor controller gets its own wires straight from the cell;
   - how long the supervisor's reserve bridges a dip. By calculation that is less than a millisecond;
   - how often vision restarts;
   - the compass, turned full circle beside the battery and the twisted motor wires, at several throttle settings.
8. Trees and buildings on foot and by bicycle, stage 6.

## Software still to write

The flight and vision software runs in the simulator. These parts need the real chips:

| Part | What it must do |
| --- | --- |
| Flight processor: start-up and drivers | Clocks, timers, all sensors, log and serial links, without missing a step of 5 ms while it writes the log or a sensor hangs |
| GNSS receiver | Set it to 10 readings per second. With its default satellites it gives [at most 3](https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf) |
| Airspeed sensor | Use its continuous mode. A single measurement takes 40 to 50 ms |
| Compass and airspeed | Read the compass on the airspeed bus. Switch both on at the start with FRONT_ON (PD7), and off and on again when they are silent. **If they stay silent, leave them off:** with a short in the cable, regulator U15 otherwise turns up to 3.6 W into heat. While they are off, keep the two lines of their bus low |
| Vision on and off | Reset line VIS_RESET (PE14) **only as open drain, never driven high,** because 3.0 V would leak into the 1.8 V reset of the vision chip. To restart vision, switch its supply off for at least a second, because its program memory has no reset. Switch it on again after the limiter tripped |
| Camera supplies | Keep the camera's reset low until at least 20 ms after CAM_POWER goes high. Its 2.8 V comes up to 14 ms late, on purpose |
| Vision chip: start-up | First program, loader for the program memory and its driver, tested with a reset or a dip at a bad moment |
| Camera driver | See [still to settle](#still-to-settle). Stamp every picture with the time of exposure, and reject missing, old, dark or damaged ones. Today `scan_picture()` always reports that it can see |
| Network on the chip | Export it with one fixed picture size; [`export.py`](../../vision/training/export.py) still leaves the size open. Feed it the camera's own pixels, because the network halves the picture itself. Then measure speed, memory and power; we want 20 pictures per second |
| Trunks | The network marks trunks as a class of their own, but [`scan.c`](../../vision/src/scan.c) only knows "obstacle". Merge the two before the scan |
| Link between the chips | Distances in checked messages, and pictures to the memory card |

The motor stop on an empty battery and the live flight data are [written](../../supervisor/README.md), but not tried on a board.

## Still to settle

- **The airspeed sensor.** Sensirion says the SDP31 is [not made for hoses](https://www.mouser.lt/pdfdocs/Sensirion_Differential_Pressure_Sensors_SDP3x_Engineering-Guidelines.pdf) without an adapter. Its larger relative [SDP810](https://www.digikey.com/en/products/detail/sensirion-ag/SDP810-500PA/6605489) has hose connections, but weighs 6 g, as much as the whole reserve of the small glider. So the SDP31 stays, with a small adapter that a printing service makes. The adapter is not designed yet.
- **The driver for the camera.** ST has [no driver for the VD55G0](https://community.st.com/imaging-sensors-49/drivers-for-vd55g0-sensor-for-stm32n6-161733) on the vision chip, only for its successor VD55G1. We write it ourselves. The plug has the [same pins](https://www1.futureelectronics.com/doc/Chongqing%20Zhongshun%20Micro/CV1222-D-79%C2%B0-Clear(VD55G0)cameramodulespec220728.pdf) as the VD55G1 modules, so the board can take CAM-5G1-081CLR when that is back in stock.
- **Trying the camera before this board exists.** ST's [P-Board, STEVAL-CAM-M0I1](https://www.st.com/en/evaluation-tools/steval-cam-m0i.html), holds the camera module and connects to the NUCLEO-N657X0-Q with the 22-pin cable in the box. The two wires of each signal pair are swapped between them; [ST says](https://community.st.com/t5/imaging-sensors/nucleo-n657x0-q-nucleo-board-with-steval-55g1mbi1/m-p/870066) that a setting in the sensor corrects that. We have not tried it, and nobody in that discussion had reported a picture yet.

## Next

1. Run the camera and the network on the Nucleo board. This can still change the vision part.
2. Settle the points under [before ordering](#before-ordering), then make the order files.

**For the bench:** a [NUCLEO-N657X0-Q](https://estore.st.com/en/nucleo-n657x0-q-cpn.html), ordered on 26 December. It holds the same vision chip in its largest package, so we can try start-up, camera link and network speed before our board exists.
