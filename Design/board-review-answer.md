# What we did with the board review

29 December 2026 · Stefan

**The [review](board-implementation-review.md) is right on almost every point about the circuit.** We checked each finding against the makers' data sheets first. The confirmed faults are corrected in the drawings of [board 2, its front board](board2-flight-vision/README.md) and the [small board](small-board/README.md). Nothing was ordered, so they cost no money. They add 19 small parts to the back board, roughly 0.1 g by estimate, and it stays 35 × 22 mm.

**Corrected means drawn and calculated.** Only the real board proves it.

## Confirmed and corrected

| What was wrong | What would have happened | Now |
| --- | --- | --- |
| The supervisor's two serial lines were swapped in the drawing | No contact between supervisor and flight processor with our software | Drawn as on board 1. The software stays as it is |
| Two contacts of the flight processor that belong together were separate | An unstable core supply | Joined, as [ST asks](https://www.st.com/resource/en/application_note/an4938-getting-started-with-stm32h74xig-and-stm32h75xig-hardware-development-stmicroelectronics.pdf) |
| The flight processor could give the motion sensor and GNSS slightly more voltage than they stand | Only with unlucky tolerances, by about 0.05 V | The motion sensor's signals use the processor's supply, and GNSS gets its signal through a divider |
| A short in the front cable could switch off the flight computer | Loss of the autopilot, not of the radio | The front sensors now branch off before the flight computer's limiter |
| A short at the receiver's 5 V could pull down the whole battery | **Loss of supervisor, radio and servos together** | Another converter, which limits the current itself |
| When the battery voltage suddenly drops, the vision chip lost its supplies in a forbidden order | Possible damage to the chip and the camera | A small circuit switches off in the right order, and small reserves bridge the time |
| The vision chip's 1.8 V could end up too low for the camera link at full speed | Lost pictures on some boards | Set to 1.80 V with more exact resistors |
| **A cable turned round did put too much voltage on the picture lines.** Our document said it did no damage | A broken vision chip | Another order of the contacts. A picture line now always meets a picture line |
| Two resistors fed the camera while it was off | Current into a camera without supply | Moved to the front board, behind the camera's switch |
| The four picture lines had different lengths and numbers of holes | Unreliable pictures | Drawn again, equally long within each board |
| Four outer contacts of the camera plug were open | A worse return path | Connected to ground |
| Holes were allowed 0.19 mm from other copper instead of 0.20 mm | Possible rejection by the maker | 0.20 mm, and no holes under the camera plug |
| A short in the antenna cable overloads the GNSS receiver | A broken receiver | A larger resistor limits it to about 57 mA |
| The bench plug for the larger airspeed sensor had another order than the sensor | An adapter cable needed | Same order |
| USB of board 2 could be powered at the wrong moment | Outside what ST allows; bench only | A small chip switches it in the right order |

## Not a fault

**The review suggests that the flight computer's limiter should stay off after a short.** We keep the kind that tries again by itself. One that stays off would end the autopilot for the rest of the flight after a single dip.

## Still open

| Point | What it needs |
| --- | --- |
| Current of receiver and servos through the battery plug, 3 A at most | Measure on board 2, after servos and receiver are chosen |
| How long the supervisor's reserve bridges a dip | Measure on board 2 |
| Contacts of the compass, 0.27 mm where Bosch asks 0.25 mm | Written agreement of JLCPCB before ordering |
| Antenna of the GNSS receiver | Choose it, then check the supply on its cable |
| The program memory of the vision chip has no reset | The flight software must switch vision off for at least a second instead of only resetting it |
| GNSS antenna plug lies opposite a converter on the small board | Move it in the final layout |
| Programmer plug of the small board is no longer made | Bare contacts for a bench adapter would replace it, which also saves room and weight. Decide at the final layout |
| Direction of most parts | Compare with the makers' drawings before ordering |

The motor stop at an empty battery and the other software findings are separate work.

## Laser-drilled holes

**The review's advice for the small board is right: with laser-drilled holes all connections fit on 35 × 22 mm.** We wrote our own program for this test, because our usual one cannot combine the two kinds of holes.

| Small board, 558 connections | Left open |
| --- | --- |
| Ordinary holes, our program, one arrangement | 27 |
| **Laser-drilled holes, three arrangements** | **0, 0 and 0** |

KiCad's rule check found no short, no wrong distance and nothing open in the arrangement we gave it. [JLCPCB makes such boards](https://jlcpcb.com/help/article/hdi-pcb-capabilities-faq) and also allows laser holes on top of drilled ones, which this test needs. It gives a price only on request. **This is a proof that it can be done, not a layout.** All tracks were 0.1 mm wide, including the supplies. Wide supplies, the camera lines, heat and noise come first in the real one. That waits for the measurements of the Ranger 600.
