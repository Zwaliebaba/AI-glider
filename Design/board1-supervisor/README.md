# Board 1: safety supervisor

Revision A: schematic, layout and manufacturing files, ready for Stefan's review. **Order only after that review and after the points under Before ordering.**

![Top side of the board](board-top.png)

The board sits between the radio receiver and everything that moves. It passes on the pilot's commands or the flight computer's, and falls back to a safe setting if both stop. In stage 1 it flies a bought glider by hand, without a flight computer.

- [schematic.pdf](schematic.pdf): the drawing to review
- [layout.pdf](layout.pdf): part positions, then top and bottom copper, at three times real size
- [gerbers.zip](gerbers.zip), [parts.csv](parts.csv) and [positions.csv](positions.csv): the three files a board maker needs
- `supervisor.kicad_sch` and `supervisor.kicad_pcb`: the source, for KiCad 10

## How it works

| Block | What it does |
| --- | --- |
| A. Power | The motor controller supplies 5 V. D1 and C2 keep the processor running through short dips when the servos pull hard. U2 makes 3.3 V. |
| B. Processor | U1 reads the receiver and generates the servo and motor signals. |
| C. Output buffer | U3 raises the signals from 3.3 V to 5 V. R9 to R14 hold all signals low while the processor is off or restarting, so the motor controller sees no throttle command. |
| D. Links and lights | Serial links to the receiver and flight computer, a measurement of the 5 V supply, and three status lights. |
| F. Programming | Plug for an ST-LINK programmer, which also carries a text console. |
| G. Plugs | Standard servo plugs. The middle pin is always plus, so a reversed servo plug does not connect 5 V to ground. |

## Review without circuit experience

These questions are about what you want, not about electronics. A "no" changes the design.

1. Are one motor and five servo outputs enough? The 80 cm glider needs one motor and two servos; a bought glider needs up to four.
2. Is it acceptable that everything plugs in with servo leads, so that you never solder?
3. Is it acceptable that servos and receiver share the motor controller's 5 V supply? If that supply fails, control is lost. This is normal in small models.
4. Do the lights tell you enough? Green: running. Blue: the pilot has control. Red: fallback active.

## What has been checked

- KiCad's electrical rule check and its board design rule check, including a comparison with the schematic, report no errors or warnings. Copper may be 0.3 mm from the board edge, less than KiCad's default of 0.5 mm.
- Every processor signal is on a pin that supports its function, according to KiCad's STM32 library.
- The connections of U2, U3 and the programmer plug match the manufacturers' documents.
- Every net joins at least two parts.

These checks find wiring mistakes, not wrong ideas. No electronics engineer has checked the design, so the first bench test below is the first proof that it works.

## Before ordering

Ask the board maker for a quote with these settings: 46 × 36 mm, two layers, 1.0 mm thick, 35 µm copper, assembly on the top side **including the through-hole plugs J1 to J9**.

1. Check that every chip and the programmer plug are in stock. Do not accept a substitute without checking it here first.
2. For resistors and capacitors without a part number, the maker may choose: 1% resistors, X7R ceramic capacitors of at least the listed voltage (16 V where none is listed), and 100 µF electrolytic capacitors in a 6.3 mm case.
3. Compare the maker's placement preview with `layout.pdf`. Rotation conventions differ between makers. Check pin 1 of U1, U3 and J10, and the polarity of C1, C2 and D1 to D4.

## Still to confirm

- **Supply voltage.** The board expects 5.0 V and must not exceed 5.5 V, the limit for U3. Some motor controllers deliver 6 V.
- **Receiver.** It must output CRSF serial data on servo-style pins. ExpressLRS documents this for many of its PWM receivers; the exact model is not chosen.
- **Radio loss.** The software assumes that the receiver stops sending when the radio link is lost. Test this on the bench.

## First bench test

Remove the propeller first.

1. Power the board with 5 V, current limited to 100 mA, through J6. Nothing else is connected.
2. Measure 3.3 V between TP3 and TP1.
3. Connect the programmer to J10 and load the software. The green light blinks.
4. Connect the receiver, then one servo, then the motor controller, testing after each step. Raise the current limit when you add the servo.
5. Switch the transmitter off. The red light comes on and the motor signal goes to zero.
