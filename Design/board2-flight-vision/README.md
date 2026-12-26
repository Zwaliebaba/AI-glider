# Board 2: flight and vision test board

26 December 2026 · Stefan

**One roomy board carries the flight computer and the vision computer, side by side but with separate power.** Stefan chose this on 26 December 2026 instead of two separate boards, to save a production round. After it comes the 35 × 22 mm board for the Ranger 600.

**It stays on the bench and does not fly.** Later that day Stefan dropped the test aircraft, and the Ranger 600 cannot carry this board. So it needs no small outline and no low mass, and whatever it does not try is first tried on the board that must fly.

**The schematic is ready for review: [schematic](schematic.pdf), page 2 for the flight half and page 3 for the vision half, and [parts](parts.csv). The small camera board has its own [schematic](camera-board.pdf) and [parts](camera-parts.csv).** The layout is not drawn yet. Sizes, masses and power are estimates.

![The two halves and what connects to them](blocks.png)

## Proposal: a large copy of the small board

**Not decided yet.** The rest of this document describes the board as drawn now. We would redraw it with the circuit of the [small board](../small-board/README.md), spread over about 100 × 80 mm.

| | As drawn now | Large copy of the small board |
| --- | --- | --- |
| Supply | 5 V | One lithium cell, or a bench supply set to 3.3 to 4.35 V |
| Dips when the motor runs | Not tested | **Tested with the real motor and battery** |
| Supervisor | On board 1 | On this board too, as in the Ranger 600 |
| Vision processor | 12 × 12 mm, contacts 0.8 mm apart | 8 × 8 mm, 0.5 mm apart, as on the small board |
| Flight processor | 144 contacts at the edge | 100 contacts underneath |
| Program memory | 64 MB, eight data lines | 16 MB, four data lines |
| Pictures for training | On a memory card | No card connection on this version of the chip. Recorded with the NUCLEO-N657X0-Q and a laptop |
| What the small board then is | A new circuit, with the finest contacts for the first time | The same circuit, only smaller |

- **For it:** the small board then changes only its size and layout. The largest unknown, the voltage dip of a single cell, is found on the bench.
- **Against it:** more is new at once, so a fault is harder to find. Three things help: test points on every supply and data line, a jumper in the supply of each processor, and board 1 as a supervisor that already works. A second version stays likely.
- **Extra on this board only:** USB for simulated sensors, the test plug, a memory card for the flight log, separate programmer plugs and lights.
- **The work so far is kept.** The circuit of the small board is drawn and checked, 179 parts, and all shared signals are on the same pins.
- **It still cannot show** whether everything fits on 35 × 22 mm, how warm three processors get in a closed shell, or whether GNSS and compass work so close to the converters.

## Does it save a round?

**Yes, one round, if the vision half does not hold up the flight half.**

| | Separate boards | Combined |
| --- | --- | --- |
| Board 1 | 1 round | 1 round |
| Flight computer | 1 | 2 rounds together |
| Vision computer | 2, because a second version is likely | |
| Small board | 1 | 1 |
| **Total** | **5** | **4** |

- **Layers do not change that.** The flight computer alone needed four layers, the combined board gets six. ST asks for [at least four, and sees four or six as the minimum](https://www.st.com/resource/en/application_note/an5967-getting-started-with-hardware-development-for-stm32n6-mcus-stmicroelectronics.pdf) for the vision chip.
- **The price is time at the start.** The first test of our flight computer waits until the vision half is drawn too.
- **Every new version also renews the flight half.** A second version therefore costs more than a second vision board would.

## The flight half works alone

A fault in the vision half must not hold up the flight half. So:

1. Each half has its own voltage converters. The flight half needs nothing from the vision half.
2. **A plug-in jumper cuts all power to the vision half.** Behind it sits a switch that the flight processor controls, and that stays off until the software turns it on.
3. Each half has its own current limiter, connected straight to the 5 V input. A short in the vision half therefore does not take the supply of the flight half, and board 1, the servos and the receiver keep theirs in both cases. The vision limiter stays off after a short until the flight processor switches it on again. The flight limiter tries again by itself.
4. The halves share only a serial link and three signals. Each has a resistor in series, so an unpowered vision chip cannot pull the flight processor down.
5. Each half has its own programmer plug, memory card and lights, and is tested on its own.

If the vision half fails, stages 3 and 4 of the [plan](../glider-design.md#build-and-test-stages) continue with the jumper out while we repair the design.

## What it tests for the small board

The [study of the 35 × 22 mm board](../small-board/README.md) shows what differs. This board takes over what it can, so that software and parts carry over:

| On the small board | On this board |
| --- | --- |
| Fewer pins on the flight processor | Every signal that both boards have is on the same pin |
| A log chip of 16 MB, no memory card | The same chip, beside the card. The card stays for long logs |
| A camera cable with 14 contacts | The same cable, plug and camera board |
| Program memory with four data lines | Eight lines here. We slow it down to the same speed to see whether the network still keeps up |
| One crystal frequency for both processors | The same 24 MHz |
| The small airspeed sensor with an adapter for hoses | The same sensor, and a plug for one with hose connections to compare it with |
| No nickel on the board | The same finish |

## Chips

| Function | Part | Stock seen in December 2026 |
| --- | --- | --- |
| Flight processor | STM32H743ZIT6, the same chip family and pins as the NUCLEO-H753ZI on the bench | [15,873 at Newark](https://www.findchips.com/search/stm32h743) |
| Vision processor | STM32N657I0H3Q, 12 × 12 mm | [252 at Newark](https://www.findchips.com/search/stm32n657) |
| Inertial sensor | ST LSM6DSV16X | [20,530 at Newark, 11,017 at Mouser](https://www.findchips.com/search/LSM6DSV16X) |
| Barometer | Bosch BMP581 | [55,518 at Mouser](https://www.findchips.com/search/BMP581) |
| Compass | Bosch BMM350, runs on 1.8 V | [2,624 at LCSC](https://www.lcsc.com/product-detail/C17225907.html) |
| GNSS receiver | u-blox MAX-M10S, antenna on a cable | [1,562 at LCSC](https://www.lcsc.com/product-detail/C4153167.html) |
| Log chip | 16 MB, GigaDevice GD25Q128EQIGR | [4,420 at Mouser](https://www.findchips.com/search/GD25Q128) |
| Airspeed sensor | Sensirion SDP31 | [85 at Mouser](https://www.findchips.com/search/SDP31), seen in October |
| Program memory for vision | 64 MB with eight data lines, Macronix MX25UM51245G | [2,975 at Mouser](https://www.findchips.com/search/MX25UM51245G) in one version |
| Camera | ST VD55G0, 644 × 604 pixels, 63° across, module CAM-5G0-079CLR | [16 at DigiKey](https://www.digikey.com/en/products/detail/stmicroelectronics/CAM-5G0-079CLR/24737792), [37 at Farnell](https://jp.farnell.com/en-JP/stmicroelectronics/cam-5g0-079clr/promodule-79deg-fov-lens-image/dp/4538917) |

- **The usual inertial sensors for flight controllers are sold out.** The [ICM-45686](https://www.findchips.com/search/ICM-45686) and ICM-42688-P show no stock at Newark or Mouser.
- **The usual small version of the flight processor is sold out too.** The [STM32H743VIT6](https://www.findchips.com/search/STM32H743VIT6) has none at Newark, Mouser and ST.
- Stock changes daily. We check it again before the layout, and once more before ordering.

### Why a larger version of the vision chip

The small board needs the STM32N6 in its 8 × 8 mm package. This board uses the same chip in 12 × 12 mm:

- Its contacts are 0.8 mm apart instead of 0.5 mm, so normal holes fit between them. That makes a mistake in the first vision layout less likely.
- It can connect a memory card. The 8 × 8 mm version has no pins for one, according to the pin data below, and we need a card to record pictures for training in stage 6.
- Both connect their program memory to the same pins. Except for the card, every pin on this board also exists on the small version, so circuit and software carry over.

**What this leaves open:** the layout with contacts 0.5 mm apart is new on the small board. The 8 × 8 mm version is available again, with [1,058 at Mouser](https://www.findchips.com/search/STM32N657Z0H3Q).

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

Board 1 passes on 5 V through its plug J9. The limiters allow 0.79 to 0.95 A for the flight half and 0.91 to 1.08 A for the vision half. The flight half needs that room for a telemetry radio, which takes short peaks while sending.

| Supply | Feeds | Peak, estimated |
| --- | --- | --- |
| 3.3 V, flight | Flight processor, sensors, GNSS, card | 0.35 A |
| 1.8 V, flight | Compass | A few mA |
| 3.3 V, vision | Picture card, camera board | 0.3 A |
| 1.8 V, vision, first | Vision processor's signals and program memory | 0.15 A |
| 1.8 V, vision, second | Camera interface and the converter inside the chip that makes its 0.8 V | 1.1 A |
| **5 V input** | **Everything together** | **about 0.8 A** |

The core of the vision chip takes about [1.5 W at worst](https://www.st.com/resource/en/application_note/an6000-how-to-build-the-discrete-power-supply-for-stm32n6-mcus-stmicroelectronics.pdf). That needs copper under the chip to spread the heat.

On the bench that 5 V comes from the bench supply. It shows nothing about the single cell of the Ranger 600.

## Pins

[pins.csv](pins.csv) lists all 90 signal pins of the two processors. [check_pins.py](check_pins.py) confirmed that each pin exists, is used once, supports its function and, except for the picture card, also exists on the small version of the vision chip.

- **Inertial sensor:** its own fast connection, with a signal when a reading is ready.
- **Barometer and compass** share a bus. **Airspeed** has another, so a stuck sensor cannot silence all three.
- **To board 1:** serial at 420,000 baud, as the supervisor software already expects.
- **To the vision half:** serial, plus a common time pulse, so that each picture can be matched with bank and pitch.

## Plugs

| Plug | For |
| --- | --- |
| Board 1 | Serial and 5 V. Cannot be plugged in the wrong way, unlike J9 on board 1. The cable splits J9's 5 V and ground over two contacts each, and crosses the serial lines: J1 pin 3 to J9 pin 2, J1 pin 4 to J9 pin 1 |
| Two programmer plugs | One for each processor, same type and cable as on board 1. The one of the vision half works at 1.8 V, which the [STLINK-V3MINIE](https://www.st.com/en/development-tools/stlink-v3minie.html) supports |
| USB | Simulated sensor values from the PC (stage 4). It does not power the board |
| **Test plug** | A second Nucleo imitates the sensors on separate pins, so the real ones stay connected |
| Telemetry radio | Serial and supply |
| Airspeed sensor with hoses | Optional second sensor, an SDP810 on a cable |
| GNSS antenna | Small coaxial plug |
| Flight battery | Measures its voltage |
| Camera | 14-pin flat cable. The 22-pin one of the NUCLEO-N657X0-Q does not fit on the small board |
| Two memory cards | Flight log and pictures |

**The camera needs a small board of its own.** The [camera module](https://www.st.com/resource/en/data_brief/cam-55g0.pdf) is under 12 mm long, plugs straight onto a board and must look out of the nose. A board of about 15 × 15 mm holds the module and its supplies, and a flat cable connects it. The design rules allow about 20 cm. We order it in the same panel, so it costs no extra round.

All plugs and parts follow the [board rules](../board-rules.md) for polarity and pin 1.

## Schematic

| File | Contents |
| --- | --- |
| [schematic.pdf](schematic.pdf) | The drawing: page 2 flight half, page 3 vision half, both A2 |
| [parts.csv](parts.csv) | Every part with its order number |
| [camera-board.pdf](camera-board.pdf), [camera-parts.csv](camera-parts.csv) | The same for the camera board |
| `board2.kicad_pro`, `camera-board.kicad_pro`, `*.kicad_sch` | The same drawings for KiCad 10 |
| `AI_Glider.kicad_sym`, `AI_Glider.pretty` | Parts that KiCad's own library lacks |

**Checked:** KiCad's electrical check reports no errors or warnings on either board. A script compared all 90 processor pins with [pins.csv](pins.csv), and the pins of 263 parts with their footprints. That does not prove that the circuit works: only the real board does.

**Look at these first:**

- **Flight half, block A, power.** It decides what still works after a fault.
- **Flight half, block H, and vision half, block G.** This is the border between the halves. The flight half works at 3.3 V and the vision chip at 1.8 V, so two small chips translate the signals. They also keep an unpowered vision chip from loading the flight processor.
- **Vision half, block A, supplies.** The vision chip is strict about the order. A small regulator first makes 1.8 V. Only when the chip asks for it do the main 1.8 V and the 3.3 V start. This follows [ST's guide](https://www.st.com/resource/en/application_note/an5967-getting-started-with-hardware-development-for-stm32n6-mcus-stmicroelectronics.pdf).
- **Symbols and footprints we drew ourselves:** four sensors, the vision chip, its program memory, the current limiters, the translators and the camera plug. We compared the sensors, the vision chip and the camera plug with the makers' drawings. The other symbols rest on the text of the data sheets.

**Still open:**

- **The airspeed sensor.** Sensirion says the SDP31 is [not made for hoses](https://www.mouser.lt/pdfdocs/Sensirion_Differential_Pressure_Sensors_SDP3x_Engineering-Guidelines.pdf) without an adapter. Its larger relative [SDP810](https://www.digikey.com/en/products/detail/sensirion-ag/SDP810-500PA/6605489) has hose connections, but weighs 6 g, as much as the whole reserve of the small glider. So the SDP31 stays, with a small adapter that a printing service makes, and the SDP810 can be plugged in on a cable to compare the two. The adapter is not designed yet. The SDP31 may be soldered only once and must not be washed.
- Flat cables exist with contacts on the same side or on opposite sides, and that reverses the order of the pins. We fix the type together with the layout of both boards.
- The ball positions of the program memory come from a parts library, and match the common standard for this package. We compare them with Macronix's own drawing before the layout.

## Rules for the layout, from the makers

- **No gold finish with nickel (ENIG).** Bosch [forbids it for the compass](https://www.bosch-sensortec.com/media/boschsensortec/downloads/handling_soldering_mounting_instructions/bst-bmm350-hs000.pdf), because nickel is magnetic. Board 1 has this finish. JLCPCB offers one other finish for six layers, [bare copper with a protective film (OSP)](https://jlcpcb.com/news/jlcpcb-6-layer-pcb-osp-finish). It must be soldered soon after production and stands only a few solder runs. For chips with solder balls, JLCPCB makes [contacts up to 0.25 mm only with gold](https://jlcpcb.com/capabilities/Capabilities), so those of the compass are 0.27 mm.
- **The camera module fits both ways round.** Turned, it puts 2.8 V on ground. The print therefore shows on which side the camera head goes.
- **Barometer:** no solder mask, copper or holes under it.
- **Vision chip at top speed:** its internal converter delivers the 0.89 V for 800 MHz, and 1,000 MHz in the neural processor, at up to 2.2 A ([data sheet](https://www.st.com/resource/en/datasheet/stm32n657i0.pdf), table 29). No external converter is needed.

## Size

**The outline is free now.** The 75 × 40 mm we planned was meant for a fuselage. On the bench a larger board, about 100 × 80 mm, leaves room for test points and lets all parts sit on one side, which is easier to measure and repair. Holes in the corners hold it on the bench and on the bicycle. The final size follows from the layout.

The GNSS receiver and compass go at the end away from the converters.

**Chosen on 26 December:** Stefan orders four camera modules CAM-5G0-079CLR, one to fly, one for the desk and two spares.

## Order of testing

1. Jumper out. Check the direction of all parts, then the supplies, with the current limited.
2. Flight half: load the software, read each sensor, write the log, and connect board 1.
3. Stage 3, the logger on foot and bicycle, can start now with the jumper still out.
4. Jumper in, on the desk. Check the vision supplies and the order in which they start, then the program memory, card and camera.
5. Let vision run at full load for 30 minutes. Measure temperature, the 5 V supply and whether GNSS reception suffers.
6. Record trees and buildings on foot and by bicycle, stage 6.

## Still to settle

- **What this board becomes**, see the proposal above.
- **The driver for the camera.** ST has [no driver for the VD55G0](https://community.st.com/imaging-sensors-49/drivers-for-vd55g0-sensor-for-stm32n6-161733) on the vision chip, only for its successor VD55G1. We write it ourselves. The plug has the [same pins](https://www1.futureelectronics.com/doc/Chongqing%20Zhongshun%20Micro/CV1222-D-79%C2%B0-Clear(VD55G0)cameramodulespec220728.pdf) as the VD55G1 modules, so the board can take CAM-5G1-081CLR when that is back in stock.
- **Trying the camera before this board exists.** ST's [P-Board, STEVAL-CAM-M0I1](https://www.st.com/en/evaluation-tools/steval-cam-m0i.html), holds the camera module and connects to the NUCLEO-N657X0-Q with the 22-pin cable in the box. The two wires of each signal pair are swapped between them; [ST says](https://community.st.com/t5/imaging-sensors/nucleo-n657x0-q-nucleo-board-with-steval-55g1mbi1/m-p/870066) that a setting in the sensor corrects that. We have not tried it, and nobody in that discussion had reported a picture yet.
- **Exact program memory.** The start-up code in the vision chip reads the first program with [simple one-line commands](https://www.st.com.cn/resource/en/user_manual/um3234-how-to-proceed-with-boot-rom-on-stm32n6-mcus-stmicroelectronics.pdf). The MX25UM51245GXDI00 should answer those after power-up. We confirm that in its datasheet.

## Next

1. Stefan chooses between the two versions above.
2. Redraw the schematic if needed, and review it.
3. Layout of both boards. On hold until Stefan asks for it: the work on obstacle avoidance in the simulator may still change the vision half.
4. Write the script that checks the direction marks.

**On the bench now:** Stefan approved a NUCLEO-N657X0-Q, [about $75](https://estore.st.com/en/nucleo-n657x0-q-cpn.html), on 26 December. It holds the same vision chip in its largest package, so we can try start-up, camera link and network speed before our board exists.
