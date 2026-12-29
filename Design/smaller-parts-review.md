# Smaller parts for the back and front boards

29 December 2026 · design at `92e4cc3` · follows the [implementation review](board-implementation-review.md)

**Both boards fit: the back board on 35 × 22 mm and the front board on 17 × 22 mm.** Smaller parts are not what unblocks the back board, though. The earlier routing trials failed because a through via needs room on both sides at once, and only a tenth of the board has that. Vias inside the pads, which the implementation review already asks for, remove that limit. Smaller parts pay for the corrections that review requires, and one of them opens the strip where the fan-out is tight.

**Nothing was routed, built or measured for this review.** Areas are computed from the KiCad files. Part data come from the makers' data sheets where we could read them, and otherwise from search results. [How this review was made](#how-this-review-was-made) says which is which.

| Back board | Courtyards on both sides | Share of 2 × 770 mm² |
| --- | --- | --- |
| As drawn | 1141 mm² | 74% |
| With the corrections of the implementation review | 1161 mm² | 75% |
| With the [first set](#first-set-low-risk) of smaller parts | 1022 mm² | 66% |
| With the [second set](#second-set-after-board-2-has-proven-it), after board 2 has proven it | 883 mm² | 57% |
| With the larger steps we [advise against for now](#not-for-this-build) | 582 mm² | 38% |

These are sums of courtyards, the room a placement without overlaps has to find. The [README of the small board](small-board/README.md) gives 56% and 51% by another measure.

## What limits the back board

- **Area free on both sides at once: 80 of 770 mm², 10%.** A through via needs such a spot. 94 of the 128 nets have pads on both sides.
- **This explains the trials in [split.md](small-board/split.md#does-the-back-board-get-easier-to-draw).** Taking the GNSS receiver off or lengthening the board to 48 mm gave area on one side, not on both. Their result holds for through vias only, and the documents should say so.
- **With a via in the pad the count works out.** The vision processor U21 has 77 used balls and about 80 free positions inside its own outline for a via down to the inner layers, against 30 to 49 needed. The flight processor U5 leaves on the top layer without any via: its 23 inner signals pass through 36, 28 and 20 gaps. The two processors have 66 signals together. Six layers as 1+4+1 are enough, and a second build-up is not needed for the present packages.
- **What still binds is local.** The strip beside U21 at the west end carries the core converter, the camera pairs and the cable connector. On the bottom side, the first 7 mm of the board are 96% covered by the cable connector J8 and the battery plug J1.
- **J8 faces inward.** The centres of its signal lands are 0.95 mm from the west edge and its mounting lands 4.2 mm, so the cable opening faces the middle of the board. On board 2 and on the front board it faces the edge. Turned, its lands move several millimetres inward and their order along the edge reverses, which changes the fan-out to U21.
- **The placement has 149 pairs of overlapping courtyards, 61 mm² together.** Parts sit 0.28 to 0.40 mm from the two processors, and the body of U5 is 0.35 mm from the board edge.

**Not tested:** no routing was run with blind vias. One trial with vias in pads would test this conclusion before the outline is fixed.

## What the corrections cost

**The corrections of the implementation review add 20 mm² net.** This is our estimate of their smallest form.

| Correction | Area (mm²) |
| --- | --- |
| Circuit that removes the supplies of the vision processor in the right order | +8.6 |
| Eight supply test pads outside the area under the processors | +5.1 |
| Second 22 µF for the supervisor's hold-up, if board 2 shows it is needed | +4.3 |
| Four fiducials | +4.0 |
| Protection against a reversed battery: TI CSD25485F5, optional | +2.6 |
| The missing 1 µF and 100 nF at the converter input of the vision processor | +2.0 |
| Enable resistor for U4, and a pad for BOOT1 | +1.8 |
| U2 as a converter that survives a short: TPS61099 with two resistors | −5.3 |
| The two bus pull-ups, moved to the front board | −2.0 |
| Antenna supply parts out, room for a filter in | −1.5 |

## First set: low risk

**These save 108 mm² of real area on the back board.** The table also redraws two courtyards for 30 mm² more, which is drawing, not room.

| Part | Now | Becomes | Saves (mm²) |
| --- | --- | --- | --- |
| J8, cable to the front | Hirose FH12-20S-0.5SH, 2.0 mm high | Hirose FH34SRJ-20S-0.5SH(50), 12.0 × 3.8 × 1.0 mm, same cable, turned to face the edge | 61 |
| J9, programming | Hirose FH26, 21 contacts at 0.3 mm | Bare pads for a spring-pin fixture: 2 × 7 pads of 0.8 mm at 1.27 mm, and seven single pads | 8.8 |
| U1, U22, regulators | TLV755 in 2 × 2 mm | TLV75530PDQNR and TLV75518PDQNR, 1 × 1 mm | 8.8 |
| U15, front sensor supply | TLV75528 in 2 × 2 mm | TLV77128PDQNR, 1 × 1 mm. Also closes the fault budget, as the implementation review proposed | 4.4 |
| Y1, Y21, crystals | 2.0 × 1.6 mm | Abracon ABM12W-24.0000MHZ-8-D1X-T3, 1.6 × 1.2 mm, or its 6 pF version for more margin | 8.5 |
| R17, R36, R21, R43, R47, R48, R49, R56 | Eight resistors | Removed. A pin setting, a direct connection or a resistor on the front board does the same job | 7.8 |
| D1, D6, diodes | SOD-523 | Nexperia PMEG3002ESFYL, 0.6 × 0.3 mm | 5.2 |
| U26, level buffer | SC-70 | SN74LVC2G17DRYR, 1.45 × 1.0 mm | 3.5 |
| U5, U10 | Courtyards of 10 × 10 mm and 3 × 3 mm | Redrawn to the body plus 0.25 mm. Only about 8.5 mm² of this is real room | 30.5 |

- **J8 is the one saving that falls where the fan-out needs it.** Spend the freed strip on the capacitors of the core converter and on the camera pairs, not on a shorter board. Room at the GNSS corner or along the plugs shortens the board but does not help U21.
- **The FH34SRJ contacts both faces of the cable.** That settles which side the contacts of a bought cable are on. A cable with a half twist then connects mirrored instead of not at all, so the mirror-safe pin order of the implementation review must come first. We could not read Hirose's land drawing, so the 61 mm² may be a few mm² off.
- **The fixture pads must keep BOOT1, reset and the debug pins of all three processors.** After a failed start from its memory the vision processor falls back to a serial start, and none of those serial ports is wired on the back board. A pad on PG10, where it reports failures, is a useful extra.
- **R28 stays.** The pull-up inside the motion sensor disappears when firmware switches off the sensor's I2C mode, which SPI firmware normally does. Removing R17 and R36 needs the pull-ups of the flight processor switched on in firmware. With the two BOOT0 pins tied to ground, the factory boot loader can no longer be started by a pin; programming over the debug pins stays.
- **Keep the pads of R20 and R42.** The smaller crystals may need a series resistor there.
- **The 0.6 × 0.3 mm diodes show no direction.** Check it electrically on the first boards. D41 and D42 on the front board must stay a type with a low voltage drop.

## Second set: after board 2 has proven it

**These save 140 mm² more.** Each changes the circuit, the software or the wiring, so board 2 should carry it first.

| Part | Becomes | Saves (mm²) | What it costs |
| --- | --- | --- | --- |
| J3, J4, J5, three servo plugs | One 9-way JST BM09B-SRSS-TB | 39.5 | The three servo leads end in one housing, so the wiring in the aircraft changes |
| J6 and J2, receiver and motor controller | One 6-way JST BM06B-SRSS-TB | 19.8 | The same |
| U25, program memory of vision | Winbond W25Q64JWUUIQ, 4 × 3 mm | 20.6 | 8 MB instead of 16 MB. Program and network are estimated under 2 MB |
| U3, supervisor | STM32G071GBU6, 4 × 4 mm | 18.9 | The supervisor software must be ported. Only the battery input moves to another pin |
| U23, 1.8 V converter | TPS6208818YFPR with a 0.24 µH coil of 1.6 × 0.8 mm | 13.8 | Six solder balls at 0.4 mm. Gives 1.782 to 1.818 V, inside the limits of the vision processor |
| U2, 5 V for the receiver | TPS610997YFFR, fixed 5 V | 6.2 | Six solder balls at 0.4 mm. Saves 11.6 against today's part; the first 5.3 are already in the corrections |
| C48 to C51, core supply | 22 µF in size 0402 | 10.6 | What is left of 22 µF at 0.85 V is not confirmed |
| U27, level translator | Nexperia 74LV1T34GX, 0.8 × 0.8 mm | 4.7 | |
| U6, 2.8 V regulator | Removed. The sensors run from 3.0 V through filters | 3.9 | Fits the shared supply the implementation review asks for |
| FB1, FB21 | Size 0201 | 1.5 | |

- **The coil for U23 needs care.** The two parts first named for it cannot be bought. Three that can: TDK TFM160808BLE-R24MTCA, Taiyo Yuden LCCNF1608KKTR24MA and Signal Transformer F1C1-160808-R24M. They saturate at 3.2 to 4.8 A.
- **R39 draws 18 mA all the time.** It is 100 Ω from the 1.8 V supply to ground, about 32 mW, and no document mentions it. With the new converter, which discharges its own output, about 1 kΩ is enough.
- **The supervisor stays in a package with visible joints.** The same chip family exists with solder balls, 12 mm² smaller still. The board has no underfill, and this is the one processor that may not fail.
- **With both sets the parts would fit on about 31 × 22 mm.** That rests on our judgement that 65% is the most a first build should carry per side. Shorten the board only when a routed layout exists.

## Not for this build

| Option | Would save (mm²) | Why not now |
| --- | --- | --- |
| GNSS receiver on the antenna, on four wires | 131 | The largest single step, and the first candidate for a second version. The modules are hobby parts without a data sheet and weigh 2.2 to 2.5 g against 0.5 g for the present one. Losing that cable loses only GNSS |
| u-blox MIA-M10Q, 4.5 × 4.5 mm, instead | 100 | None in stock. [small-glider.md](small-glider.md) calls it no longer available; the u-blox data sheet of January 2026 lists it in first production again |
| Wires soldered to pads instead of plugs, battery on a lead | 116 more | Every servo change becomes soldering on a board that cannot be repaired |
| Vision processor in its 6 × 6 mm package | 28 | No track fits between its pads on any layer, and it may need a second build-up. Saves on the top side only |
| Flight processor with 169 balls, 7 × 7 mm | 5 to 13 | Needs 6 to 11 more capacitors, and vias where today none are needed. Take it only if the present part cannot be bought |
| Supervisor with solder balls | 12 to 26 | See above. The STM32G0B1 in that form is sold only by the reel of 5,000 with 30 weeks' wait |
| Limiters U4 and U20 as TPS22950 | 9 | The worst-case current through the battery plug rises from 2.2 A to between 2.75 and 3.25 A, and the vision limiter would retry instead of staying off |
| Resistors and capacitors of 0.4 × 0.2 mm | 16 | 45 parts and a finer assembly class on a first build, for 1% of the area and no gain for the fan-out |
| Board-to-cable plug pair on a custom cable to the front | 48 on the front board | Custom cable, 10 insertions, no lock |
| Smaller antenna socket | 13 | Only if the antenna is sold with that plug |
| No 5 V converter | 23 | No receiver maker specifies 3.0 to 4.35 V. Test the chosen receiver first |

## Front board

**The loaded side falls from 79% to 46% of 17 × 22 mm.** The version that flies is not drawn yet: the file holds the bench version of 17 × 29 mm.

| Part | Becomes | Saves (mm²) |
| --- | --- | --- |
| J41, cable | Hirose FH34SRJ-20S-0.5SH(50), as on the back board | 61 |
| U41, U42, U43, U51, regulators | The same chips in 1 × 1 mm: TLV75518PDQNR twice, TLV75512PDQNR, TLV75528PDQNR | 39.5 |
| Resistors and capacitors | The sizes the back board already has; 2.2 µF in 0201 at the regulator outputs | 16.8 |
| X41, clock | ECS-1612MV-120-CN-TR, 1.6 × 1.2 mm | 5.4 |
| D41, D42 | ROHM RB521CM-30T2R, 1.0 × 0.6 mm | 3.7 |

- **After board 2:** a compass that runs from one supply, MEMSIC MMC5603NJ, removes the 1.8 V regulator and saves 9 mm² more. It needs 2.2 µF at its supply pin. We could not read its data sheet.
- **The camera plug J42 has lands of 0.18 mm at 0.35 mm pitch.** That is below JLCPCB's stated smallest pad, on a board that cannot have a nickel finish. Get JLCPCB's written acceptance before ordering, or use another maker for this board.
- Today's cable connector sets the 17 mm width. The FH34SRJ is 12.0 mm long, so the board can probably become narrower. Nobody has placed it.

## To add to the implementation review

A second reviewer checked eight of its main findings again, and all eight hold. These points are new or correct it:

- **Its 200 kΩ / 100 kΩ divider for U23 is still too low** with ordinary 1% resistors: 1.741 V at worst, under the 1.746 V limit. The fixed 1.8 V converter in the second set is the better repair.
- **The converter input of the vision processor has one 1 µF and one 100 nF capacitor fewer than ST lists.** On the back board, C59 lies under the balls with its two pads exchanged, and C60 sits about 6 mm away on the other side.
- **C16 is too small.** It is the only capacitor at the output of U15 and sits at the regulator's lower limit. A 2.2 µF part fits the same pads.
- **Board 2 would not predict the converter of the vision processor.** Its supply and core balls each hang on one via with 0.2 mm tracks, and three of the four output capacitors on 6 to 11 mm of such track. Correct this before board 2 is ordered, and use the same pattern on the back board.
- **No panel tab may sit on the edge beside U5,** and none at J8.
- **The back board needs a soldering order: bottom side first, top side last.** The GNSS module tolerates one pass, upright.
- **One stencil thickness cannot serve that side.** The GNSS module asks for 0.15 mm and the fine parts for 0.10 mm, so the stencil needs a step.
- **A capture pad of 0.26 to 0.28 mm leaves no legal track between the pads of U21.** With 0.25 mm one fits, by 0.010 mm. Draw the fan-out so that no track has to pass between pads on the top layer, and ask the maker to confirm.
- **The camera pairs must cross under U21.** R56, C64 and R45 lie on that crossing today.
- **The smallest circuit for the supply-removal fault costs about 9 mm², and its margin is not shown.** By calculation it has 0.5 ms against 0.3 ms needed, and the supply it watches falls about as fast. Its detector would also switch the vision computer off whenever the cell dips to about 3.0 V. Only board 2 can settle this.
- **PE14 must be an open-drain output without pull-up.** Driven high at 3.0 V, the leakage of D6 lifts the reset pin of the vision processor by an unknown amount.
- **No drawing names a standard, a class or a layer build-up.** Put IPC-6012 class 2, the build-up, and filled and capped vias in pads on the order drawings. This is a gap in the papers, not a fault.

**Checked and found right:** the pull-downs R7 to R10 hold motor and servo signals low while the supervisor restarts; the vision processor can start from U25 on the pins it is wired to; the compass, at 2.8 V, is within its limits on the shared bus; both level translators have valid thresholds and tolerate an unpowered vision side; the crystals start with margin; the open pins of the GNSS module are meant to be open.

**Outside this review, and not verified:** one reviewer counted about 2.9 million instructions for the worst detour calculation of the flight software on a PC. That may not fit the 5 ms step on the flight processor. It needs a measurement on the real chip.

## What board 2 must carry

Board 2 predicts the back board only if it has the same parts. Before it is ordered, add:

1. The same layer build-up with vias in the pads of U21 and U5, from the same maker, with X-ray and one cross-section.
2. The FH34SRJ connector at both ends with the real 200 mm cable: camera errors, the lock, repeated insertion.
3. The capacitor sizes the back board will have: 22 µF in 0402 on the core supply, 2.2 µF in 0201 at the regulator outputs.
4. The 1 × 1 mm regulators, both small converters, and the supply-removal circuit with room to measure it.
5. The 4 × 3 mm memory, with repeated cold starts of the vision processor.
6. The STM32G071 as supervisor, with the full supervisor tests.
7. The 1.6 × 1.2 mm crystals and oscillator.
8. A spring-pin fixture on pads in place of J9.
9. The eight resistors left out.
10. The merged 9-way and 6-way plugs with the real servo leads, also plugged in wrongly.

Board 2 carries today's packages at all these places, so each point is a change to its drawing.

## Open questions

- Will JLCPCB quote six layers as 1+4+1 at 0.8 mm, with a 0.10 mm laser via stacked on a 0.15 mm buried via under U21, and at what price for five boards? We found no price.
- Which pad does the maker accept under U21: 0.25 mm, or ST's 0.28 mm?
- Hirose's land drawing for the FH34SRJ, and how many insertions it allows.
- Do merged plugs suit the wiring in the aircraft?
- Is 8 MB enough for the vision program?
- The plugs stand 4.25 mm high and leave about 4 mm for their wires in the 12 mm space. Is that enough, or should they lie flat?
- Mass: by the project's own estimate both sets bring the board from 4.0 g to about 3.4 g. No part was weighed.

## How this review was made

Nine AI reviewers worked on it. Four looked for smaller parts: one for the supplies; one for the processors, memories and clocks; one for GNSS, sensors and the front board; one for plugs, cables, resistors and capacitors. One gave a second opinion on the implementation review. Three others then tried to refute every proposal and finding. The last one added up the areas and judged the fan-out.

| | Confirmed | Corrected | Could not be checked |
| --- | --- | --- | --- |
| 48 proposals for smaller parts | 30 | 16 | 2 |
| 12 findings of the second opinion | 5 | 6 | 1 |

The tables above use the corrected numbers. No proposal was refuted outright, but several were corrected so far that we advise against them.

**What the numbers rest on**

- **Areas** are courtyard areas from `small-board.kicad_pcb` and `front-board.kicad_pcb`. For a new part we took its body plus 0.25 mm on every side.
- **Read in the maker's document:** the three STM32 data sheets and their hardware guides, the TI regulators and logic parts, the u-blox MAX-M10S, the Bosch and ST sensors, and JLCPCB's pages on boards, assembly and laser vias.
- **From search results only:** Hirose, JST, Winbond, Abracon, ECS, Nexperia and MEMSIC parts, and every stock figure. Stock was seen in late December 2026 and changes daily.
- **From memory, not checked:** how much capacitance the small capacitors keep under voltage. Read the makers' curves before any capacitor is made smaller.
- **Not done:** no routing, no rule check in KiCad, no quotation, no board, no measurement.

## Examined and rejected

The reviewers looked at these alternatives and dropped them before proposing anything. They are listed so that nobody has to look again.

**Processors and memory**

- **Flight processor without a ball grid package.** STM32F746, F723, H725, H7A3, H747, H563, G474 and U575 exist in chip-size packages. Each fails on one of: 0.35 mm pitch, no stock, missing pins, or too little speed for the flight software.
- **STM32H7R3 or H7S3:** needs a separate program memory, so one chip more.
- **The other 6 × 6 mm variant of the vision processor (A0H3QG):** three used pins are missing.
- **Processors without a crystal:** the internal clocks drift 1 to 5%, too much for the 420 kbaud and 2 Mbit/s links.
- **One clock for both processors, or the camera clock sent over the cable:** different supply voltages, no spare contact, and a 12 MHz edge beside the camera pairs.
- **Flight log of 8 MB:** 16 MB is exactly one flight of maximum length.
- **Program memory of 16 MB in 3 × 3 mm (GD25LE128EXH):** no stock found.
- **No level translators:** the flight processor needs 2.1 V for a high and gets 1.8 V, and an unpowered vision processor would be fed through its pins.

**Supplies**

- **Regulators and converters with 0.35 mm pitch** (TPS7A02, TPS62802): under 1 mm² gain each, below the pitch this build can assemble.
- **TPS6282618 for U23,** the candidate of the implementation review: larger than the TPS6208818 with its coil. Keep it as the fallback if bare-die parts are refused.
- **One regulator with a switch for both 1.8 V supplies of the vision processor:** breaks ST's switch-off order.
- **A regulator instead of the 3.0 V converter:** 0.4 W of heat on this board.
- **No U4, or a switch in place of U15:** removes the separation that keeps a fault in one part from reaching the supervisor or the flight processor.
- **A converter for the camera's 1.2 V on the front board:** a coil beside the compass.
- **10 µF in size 0201, or 22 µF in 0402 at cell voltage:** too little capacitance left under voltage (from memory, not checked).

**GNSS and sensors**

- **A bare u-blox chip, or the MIA-M10C:** the parts they need around them cancel the gain.
- **SAM-M10Q with its own antenna:** 5.6 g.
- **An antenna on the back board:** needs a clear area several times the socket, beside two converters.
- **Another motion sensor or barometer:** all current ones have the same outline as the LSM6DSV16X and the BMP581.
- **Airspeed from two barometers:** each drifts 0.5 Pa per kelvin, against 25 Pa of signal at 6.4 m/s. The SDP31 stays, and nothing smaller exists.
- **AK09918C compass:** runs on 1.8 V only, so the regulator would stay.

**Plugs and small parts**

- **Plugs that lie flat:** larger on the board. They only lower the height from 4.25 to 2.95 mm.
- **Other small plug families** (JST SUR and ACH, Molex Pico-EZmate, Hirose DF52): larger on the board, or they need a press tool, and no servo comes with them.
- **One 15-way plug for everything:** not in stock, and one harness for the whole aircraft.
- **A cable with 17 or 18 contacts:** at most 7 mm², and it breaks the ground-signal-ground order.
- **Tag-Connect for programming:** three holes through all layers, and one pattern serves one processor.
- **Resistor arrays:** only R7 to R10 are four equal resistors, and they sit on two sides.
- **No status lights or no pull-downs:** saves 11 and 15 mm², but removes what the pilot sees and what keeps the outputs safe during a restart.
- **The plugs on a small second board above the bottom side:** adds about 0.3 g and 0.8 mm of height, hangs six plugs on one row of pins, and blocks repair under it.

