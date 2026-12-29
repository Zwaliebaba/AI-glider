# Board 1: safety supervisor

Revision B: schematic, layout and manufacturing files. **Ordered at JLCPCB on 25 December 2026.** JLCPCB's production file was compared with this design before approval: copper, holes, solder openings and text match. The boards come in a 70 × 70 mm frame; bend it off slowly along the grooves.

![Top side of the board](board-top.png)

The board sits between the radio receiver and everything that moves. It passes on the pilot's commands or the flight computer's, and falls back to a safe setting if both stop. It stays on the bench: there it drives the real servos and motor, and proves the supervisor software for the small board that flies.

- [schematic.pdf](schematic.pdf): the drawing to review
- [layout.pdf](layout.pdf): part positions, then top and bottom copper, at three times real size
- [gerbers.zip](gerbers.zip), [parts.csv](parts.csv) and [positions.csv](positions.csv): the three files a board maker needs
- [jlcpcb/](jlcpcb/): the parts and positions in JLCPCB's format, for use with the same `gerbers.zip`
- `supervisor.kicad_sch` and `supervisor.kicad_pcb`: the source, for KiCad 10. `AI_Glider.pretty` holds the pads of the programmer plug

## How it works

| Block | What it does |
| --- | --- |
| A. Power | The motor controller supplies 5 V. D1 and C2 carry the processor through dips of about a millisecond when the servos pull hard. The servos, receiver and U3 have no such reserve. U2 makes 3.3 V. |
| B. Processor | U1 reads the receiver and generates the servo and motor signals. |
| C. Output buffer | U3 raises the signals from 3.3 V to 5 V. It works from 4.5 to 5.5 V. R9 to R14 hold all signals low while the processor is off or restarting, so the motor controller sees no throttle command. |
| D. Links and lights | Serial links to the receiver and flight computer, a measurement of the 5 V supply, and three status lights. |
| F. Programming | Plug for an ST-LINK programmer, which also carries a text console. |
| G. Plugs | Standard servo plugs. On the three-pin plugs the middle pin is always plus, so a reversed servo plug does not connect 5 V to ground. **The four-pin plug J9 has no such protection:** mark its cable. |

## Decided by Stefan

- One motor and five servo outputs are enough.
- Servos and receiver share the motor controller's 5 V supply. If that supply fails, control is lost.
- Everything plugs in with servo leads, and three lights show the state.

## What has been checked

- KiCad's electrical rule check and its board design rule check, including a comparison with the schematic, report no errors or warnings. Copper stays at least 0.5 mm from the board edge.
- Every processor signal is on a pin that supports its function, according to KiCad's STM32 library.
- The connections of U2, U3 and the programmer plug match the manufacturers' documents, and the pads of the programmer plug follow Samtec's recommendation.
- U1, U2 and U3 each have a capacitor within 4 mm of their supply pin.
- The supervisor software uses exactly these pins, checked by running the real program on a simulated processor.
- Every net joins at least two parts.

These checks find wiring mistakes, not wrong ideas. No electronics engineer has checked the design, so the first bench test below is the first proof that it works.

## How to order

Ask the board maker for a quote with these settings: **48 × 36 mm**, two layers, 1.6 mm thick, 35 µm copper, ENIG finish (flat enough for U1 and U3), assembly on the top side **including the through-hole plugs J1 to J9**.

1. Check that every part in `parts.csv` is in stock. Resistors, ceramic capacitors and pin headers may be replaced by equal ones: 1%; X7R with at least the same voltage; 2.54 mm pitch with 0.64 mm square pins. Do not accept another chip, programmer plug, diode, LED or electrolytic capacitor without checking it here first. For U1, the STM32G0B1KBT6 is the same chip for a smaller temperature range and also fits, but distributors had none in stock on 25 December 2026. Part numbers ending in **N** have a different pin layout and do not fit.
2. Tell the maker that `positions.csv` gives **pin 1** for the plugs J1 to J9 and the centre for all other parts.
3. Compare the maker's placement preview with `layout.pdf`. Rotation conventions differ between makers. Check pin 1 of U1, U3 and J10, and the polarity of C1, C2 and D1 to D4.

**At JLCPCB** some parts are other brands than in `parts.csv`, because its stock differs: U1, U2, D1, D3 and J1 to J9. They have the same pins and fit the same pads. If J10 is out of stock, use C7465995, which differs only in gold thickness. Do not use the version ending in `-K-A`: it has pegs that need holes. The rotations were checked in JLCPCB's preview and in the picture its engineers sent on 25 December 2026. J10's pin 1 is at the top left and its keying slot belongs on the left, on the side of the odd pins. Check that slot on the real board before plugging in the programmer cable.

## Still to confirm

- **Supply voltage.** The board needs 4.5 to 5.5 V at the plugs, also while all servos move at once. Some motor controllers deliver 6 V, which is too much. Choose one whose 5 V output covers the stall current of the chosen servos plus the receiver, and measure it under load. A processor that keeps running does not help if the receiver restarts.
- **Signal levels.** Whatever connects to J7, J8 and J9 must use 3.3 V signals. The 100 Ω resistors do not convert 5 V.
- **Motor controller.** It must stop the motor at 1000 µs and also when the signal disappears. Neither is certain until measured.
- **Receiver.** It must output CRSF serial data on servo-style pins. Stefan has a RadioMaster ER4 for this. In its web page, set output 2 to serial TX and output 3 to serial RX, with protocol CRSF. Output 2 goes to J7. Output 3 goes to J8 and carries the [live flight data](../../supervisor/README.md#live-flight-data-on-the-transmitter); flying works without it. Configure output 3 before you connect it. This follows from the ExpressLRS sources and has not been tried yet.
- **Radio loss.** The software assumes that the receiver stops sending when the radio link is lost or reports zero link quality. The ExpressLRS sources show that it stops sending stick positions. Test this on the bench, and also what the receiver sends just after power-up.

## First bench test

**Remove the propeller, and unplug the motor whenever a programmer is connected.** A debugger that halts the processor can leave the last throttle pulse repeating.

**Use one 5 V source at a time.** The plus pins of J1 to J9 are all connected, so a bench supply on J6 and a motor controller on J1 would feed each other. The programmer only senses the voltage and does not feed the board.

1. Before power: check pin 1 of U1, U3 and J10, the polarity of C1, C2 and D1 to D4, and that 5 V and 3.3 V are not shorted to ground.
2. Power the board with 5.0 V, current limited to 100 mA, through J6. Nothing else is connected.
3. Measure 3.3 V between TP3 and TP1.
4. Connect the programmer to J10 and load the [supervisor software](../../supervisor/README.md). The green light blinks. Do this before you connect a servo: an empty processor can drive S1 high.
5. Compare the supply voltage on the text console with a multimeter.
6. Switch off, connect the receiver, switch on and test. Then do the same with one servo and a higher current limit, and then with all servos.
7. **Switch off and disconnect the bench supply.** Only then connect the motor controller, which now supplies the 5 V. Keep the motor unplugged and check that all servos moving at once do not restart the receiver or make the red light blink. The light misses dips shorter than 0.1 seconds, so use an oscilloscope if you have one.
8. Connect the motor, still without a propeller. Arm, raise the throttle and switch the transmitter off. The red light comes on and the motor stops.
9. Switch the transmitter on with the throttle still up. The servos respond, and the motor stays off until you lower the throttle.
10. With the motor running, pull the receiver's plug. The motor must stop within a second. Also try the motor controller with its signal wire pulled.
