# Board 2: flight and vision test board

26 December 2026 · Stefan

**One roomy board carries the flight computer and the vision computer, side by side but with separate power.** It flies in the EasyStar 3 behind board 1. Stefan chose this on 26 December 2026 instead of two separate boards, to save a production round. After it comes the 35 × 22 mm board for the Ranger 600.

**The schematic of the flight half is ready for review: [schematic](flight-half.pdf) and [parts](parts.csv).** The vision half and the layout are not drawn yet. Sizes, masses and power are estimates.

![The two halves and what connects to them](blocks.png)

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
- **The price is time at the start.** The first flight with our flight computer waits until the vision half is drawn too.
- **Every new version also renews the flight half.** A second version therefore costs more than a second vision board would.

## The flight half works alone

A fault in the vision half must not delay flying. So:

1. Each half has its own voltage converters. The flight half needs nothing from the vision half.
2. **A plug-in jumper cuts all power to the vision half.** Behind it sits a switch that the flight processor controls, and that stays off until the software turns it on.
3. Each half has its own current limiter, connected straight to the 5 V input. A short in the vision half therefore does not take the supply of the flight half, and board 1, the servos and the receiver keep theirs in both cases. The vision limiter stays off after a short until the flight processor switches it on again. The flight limiter tries again by itself.
4. The halves share only a serial link and three signals. Each has a resistor in series, so an unpowered vision chip cannot pull the flight processor down.
5. Each half has its own programmer plug, memory card and lights, and is tested on its own.

If the vision half fails, we fly stages 3 to 6 with the jumper out and repair the design meanwhile.

## Chips

| Function | Part | Stock seen in December 2026 |
| --- | --- | --- |
| Flight processor | STM32H743ZIT6, the same chip family and pins as the NUCLEO-H753ZI on the bench | [15,873 at Newark](https://www.findchips.com/search/stm32h743) |
| Vision processor | STM32N657I0H3Q, 12 × 12 mm | [252 at Newark](https://www.findchips.com/search/stm32n657) |
| Inertial sensor | ST LSM6DSV16X | [20,530 at Newark, 11,017 at Mouser](https://www.findchips.com/search/LSM6DSV16X) |
| Barometer | Bosch BMP581 | [55,518 at Mouser](https://www.findchips.com/search/BMP581) |
| Compass | Bosch BMM350, runs on 1.8 V | [2,624 at LCSC](https://www.lcsc.com/product-detail/C17225907.html) |
| GNSS receiver | u-blox MAX-M10S, antenna on a cable | [1,562 at LCSC](https://www.lcsc.com/product-detail/C4153167.html) |
| Airspeed sensor | Sensirion SDP31 | [85 at Mouser](https://www.findchips.com/search/SDP31), seen in October |
| Program memory for vision | 64 MB with eight data lines, Macronix MX25UM51245G | [2,975 at Mouser](https://www.findchips.com/search/MX25UM51245G) in one version |
| Camera | ST VD55G1 with a lens of 80° diagonal, 65° across, module CAM-5G1-081CLR | **Not found in stock yet** |

- **The usual inertial sensors for flight controllers are sold out.** The [ICM-45686](https://www.findchips.com/search/ICM-45686) and ICM-42688-P show no stock at Newark or Mouser.
- **The usual small version of the flight processor is sold out too.** The [STM32H743VIT6](https://www.findchips.com/search/STM32H743VIT6) has none at Newark, Mouser and ST.
- Stock changes daily. We check it again before the layout, and once more before ordering.

### Why a larger version of the vision chip

The small board needs the STM32N6 in its 8 × 8 mm package. This board uses the same chip in 12 × 12 mm:

- Its contacts are 0.8 mm apart instead of 0.5 mm, so normal holes fit between them. That makes a mistake in the first vision layout less likely.
- It can connect a memory card. The 8 × 8 mm version has no pins for one, according to the pin data below, and we need a card to record pictures for training in stage 7.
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

Board 1 passes on the 5 V of the motor controller through its plug J9. The limiters allow 0.79 to 0.95 A for the flight half and 0.91 to 1.08 A for the vision half. The flight half needs that room for a telemetry radio, which takes short peaks while sending.

| Supply | Feeds | Peak, estimated |
| --- | --- | --- |
| 3.3 V, flight | Flight processor, sensors, GNSS, card | 0.35 A |
| 1.8 V, flight | Compass | A few mA |
| 3.3 V, vision | Vision processor, card, camera board | 0.3 A |
| 1.8 V, vision | Vision processor, program memory; also feeds the converter inside the chip that makes its 0.8 V | 1.2 A |
| **5 V input** | **Everything together** | **about 0.8 A** |

The core of the vision chip takes about [1.5 W at worst](https://www.st.com/resource/en/application_note/an6000-how-to-build-the-discrete-power-supply-for-stm32n6-mcus-stmicroelectronics.pdf). That needs copper under the chip to spread the heat.

The motor controller of the EasyStar 3 gives 3 A, shared with receiver and servos. Before the first flight we measure that supply with everything moving and vision on. If it dips too far, this board gets a supply of its own.

## Pins

[pins.csv](pins.csv) lists all 84 signal pins of the two processors. [check_pins.py](check_pins.py) confirmed that each pin exists, is used once, supports its function and, except for the picture card, also exists on the small version of the vision chip.

- **Inertial sensor:** its own fast connection, with a signal when a reading is ready.
- **Barometer and compass** share a bus. **Airspeed** has another, so a stuck sensor cannot silence all three.
- **To board 1:** serial at 420,000 baud, as the supervisor software already expects.
- **To the vision half:** serial, plus a common time pulse, so that each picture can be matched with bank and pitch.

## Plugs

| Plug | For |
| --- | --- |
| Board 1 | Serial and 5 V. Cannot be plugged in the wrong way, unlike J9 on board 1. The cable splits J9's 5 V and ground over two contacts each, and crosses the serial lines: J1 pin 3 to J9 pin 2, J1 pin 4 to J9 pin 1 |
| Two programmer plugs | One for each processor, same type and cable as on board 1 |
| USB | Simulated sensor values from the PC (stage 4). It does not power the board |
| **Test plug** | A second Nucleo imitates the sensors on separate pins, so the real ones stay connected |
| Telemetry radio | Serial and supply |
| GNSS antenna | Small coaxial plug |
| Flight battery | Measures its voltage |
| Camera | 22-pin flat cable, wired like the camera plug of the [NUCLEO-N657X0-Q](https://st.com/resource/en/user_manual/um3417-stm32n6-nucleo144-board-mb1940-stmicroelectronics.pdf) |
| Two memory cards | Flight log and pictures |

**The camera needs a small board of its own.** The [camera module](https://st.com/resource/en/data_brief/cam-55g1.pdf) is under 15 mm long, plugs straight onto a board and must look out of the nose. A board of about 15 × 15 mm holds the module and its supplies, and a flat cable connects it. The design rules allow about 20 cm. We order it in the same panel, so it costs no extra round.

All plugs and parts follow the [board rules](../board-rules.md) for polarity and pin 1.

## Schematic of the flight half

| File | Contents |
| --- | --- |
| [flight-half.pdf](flight-half.pdf) | The drawing, on one A2 sheet |
| [parts.csv](parts.csv) | Every part with its order number |
| `flight-half.kicad_pro`, `flight-half.kicad_sch` | The same drawing for KiCad 10 |
| `AI_Glider.kicad_sym`, `AI_Glider.pretty` | Parts that KiCad's own library lacks |

**Checked:** KiCad's electrical check reports no errors or warnings. A script compared all 51 pins of the flight processor with [pins.csv](pins.csv), and all pins of 123 parts with their footprints. That does not prove that the circuit works: only the real board does.

**Look at these first:**

- **Block A, power.** It decides what still works after a fault.
- **Block H, the border with the vision half.** Its four signals end at test points until the vision half is drawn.
- **Block C, sensors.** We drew the symbols of these four parts ourselves, from the makers' documents.

**Still open in this half:**

- Barometer, compass and airspeed sensor have no footprint yet. We draw them for the layout, from the makers' drawings.
- How the two hoses attach to the airspeed sensor. It may need a holder over the chip.
- The airspeed sensor may be soldered only once and must not be washed, so it goes on the side that is soldered last.

## Size and place in the aircraft

**Target: 75 × 40 mm with parts on both sides, about 20 g.** The parts cover roughly 45% of both sides.

The maker of the EasyStar 3 publishes no inside dimensions, so we do not know yet whether this fits together with board 1. **Before the layout starts, the fuselage must be measured.** A cardboard piece of 75 × 40 × 20 mm for this board and one of 48 × 36 × 20 mm for board 1 show it best, with the battery in place. If it is too tight, we change the outline.

The GNSS receiver and compass go at the end away from the converters. The motor and its cables stay as far from the compass as the fuselage allows.

## Order of testing

1. Jumper out. Check the direction of all parts, then the supplies, with the current limited.
2. Flight half: load the software, read each sensor, write the log, and connect board 1.
3. Stage 3 can fly now, with the jumper still out.
4. Jumper in, on the desk. Check the vision supplies and the order in which they start, then the program memory, card and camera.
5. Let vision run at full load for 30 minutes. Measure temperature, the 5 V supply and whether GNSS reception suffers.
6. Fly with vision as a passenger.

## Still to settle

- **Fuselage size**, as above. It decides the outline.
- **The camera module.** The 160° version is [in stock](https://www.findchips.com/search/CAM-5G1-081CLR), but its view is far too wide for us. The best alternative found is the [AppleEye AE-CCM-GS-VD55G1-M-65](https://appleye.co.il/product/ae-ccm-gs-vd55g1-m-65/): the same sensor, 82° diagonal and 66° across, which [is enough](../obstacle-avoidance.md#one-camera-is-enough), 5 × 5 × 3.3 mm. The maker publishes no price, stock or minimum order, so we need a quote before we draw the camera board.
- **Maximum speed with the converter inside the vision chip.** ST's top speed needs 0.89 V. We confirm in the datasheet that the internal converter delivers it; otherwise an external one is added.
- **Exact program memory.** The start-up code in the vision chip must support the version that is in stock.

## Next

1. Confirm the open points on the vision chip in ST's documents.
2. Stefan reviews the schematic of the flight half. Meanwhile we draw the vision half.
3. Layout, once the fuselage is measured.
4. Write the script that checks the direction marks.

**Optional and useful now:** a NUCLEO-N657X0-Q, [about $75](https://estore.st.com/en/nucleo-n657x0-q-cpn.html). It holds the same vision chip in its largest package, so we can try start-up, camera link and network speed before our board exists.
