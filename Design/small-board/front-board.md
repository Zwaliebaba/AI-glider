# The front board for the glider: 17 × 22 mm

30 December 2026 · for Stefan

**It fits. All parts and all connections of revision 3 go on 17 × 22 mm, with ordinary drilled holes.** That took two smaller types of part: the cable plug and the four regulators. Even 20 mm worked in every trial. This is a trial, not a board to order: the nose has not been measured yet.

![Both sides of the trial, 17 × 22 mm](front-22.png)

## Results

Four arrangements of the parts per height, drawn by the routing program under the same rules as revision 3: six layers, holes of 0.20 mm in 0.35 mm of copper, tracks of 0.1 mm or more, 0.2 mm from a hole to other copper.

| Height (17 mm wide) | Parts placed | Every connection drawn |
| --- | --- | --- |
| **22 mm** | 4 of 4 | **4 of 4** |
| 20 mm | 4 of 4 | 4 of 4 |
| 19 mm | 3 of 4 | 2 of 4 |
| 18 mm | 0 of 4 | |

- **Draw it at 22 mm, and keep 20 mm in reserve** for a nose that turns out tight. At 22 mm the parts, with the space around them, cover 61% of the back; at 20 mm 68%, which leaves less room to repair anything.
- **KiCad's rule check** finds no short, no wrong distance and nothing open in the 22 mm version shown here. It reports one ground contact of the cable plug with a single link to the ground copper, which is harmless. One other arrangement at 22 mm and one at 20 mm still had a track slightly too close to its neighbour.
- **The layout matches the schematic** on all 174 contacts, compared by script.
- **The camera lines are the same as on revision 3:** 4.8 mm for the clock, 6.6 mm for the picture, one hole each.
- **The compass is no closer to the camera's supplies than before:** 7.9 mm to the nearest of those tracks, against 4.9 mm on revision 3. The nearest large capacitor is at 8.3 mm, against 10.1 mm. Its metal ends can be magnetic, so calibrate the compass on the finished board.

## What changed

| Part | Revision 3 | This trial |
| --- | --- | --- |
| Cable plug J41 | Hirose FH12, 2.0 mm high | [Hirose FH34SRJ-20S-0.5SH(50)](https://www.farnell.com/datasheets/3932894.pdf), 12.0 × 3.8 × 1.0 mm |
| Regulators U41, U42, U43, U51 | TLV755 in SOT-23 and 2 × 2 mm | The same chips in 1 × 1 mm: TLV75518PDQNR (two), TLV75512PDQNR, TLV75528PDQNR |
| Screw holes | Two | None |
| Measuring points | Beside the camera | The same, all eight, in new places |

- **The three capacitors of 47 µF stay, and so does the rest of the circuit** that switches the camera's supplies off in the right order.
- **The clock and the diodes keep their present size.** The smaller ones from the parts study are not needed.
- **The small regulators cool no worse:** TI gives [168 °C per watt](https://www.ti.com/lit/ds/symlink/tlv755p.pdf) against 231 for the SOT-23 type. Each has a hole to the ground layers in its middle contact.
- **Stock,** as the shops' pages showed it: the plug [3,000 at LCSC](https://lcsc.com/product-detail/FFC-FPC-Flat-Flexible-Connector-Assemblies_HRS-Hirose-FH34SRJ-20S-0-5SH-50_C2802370.html) (November), and at DigiKey the regulators for [1.8 V](https://www.digikey.nl/en/products/detail/texas-instruments/TLV75518PDQNR/9356530) 1,410, [1.2 V](https://www.digikey.nl/en/products/detail/texas-instruments/TLV75512PDQNR/9356526) 4,957 and [2.8 V](https://www.digikey.nl/en/products/detail/texas-instruments/TLV75528PDQNR/9356534) 645.

## The cable plug

- **It counts its contacts from the other end.** With the contacts up, contact 1 of the FH34 is on the right and that of the FH12 on the left. The schematic of this trial is adapted, so the cable meets the same signals in the same places as on revision 3. A script compared both boards.
- **The back board needs the same care.** If its plug J8 also becomes an FH34, turn round its numbering too, and let it open towards the edge. Then repeat the 45 × 22 mm trial, because that moves its contacts.
- **It takes the same cable:** 20 contacts, 0.5 mm apart, 10.5 mm wide, 0.3 mm thick at the ends. Hirose asks for gold-plated contacts and only 1.5 mm of bare conductor. Many standard cables have more, and what sticks out can touch something. Look at this when choosing the cable.
- **It allows 20 insertions.** Its lock flips up on the side away from the cable, so keep room for a fingernail or tweezers there.

## Still open

- **The nose.** [Measure](../measurements.md) its width and height, and how far back a cardboard strip of 17 × 22 mm goes in.
- **Thickness of the board.** The trial assumes 1.6 mm, like revision 3. A thinner one is lighter, but changes the layer build and with it the width of the camera lines.
- **Direction of the new parts.** Contact order comes from the makers' drawings and data sheets, but add both types to the [direction table](../board2-flight-vision/directions.csv) and have them checked by someone else before an order.
- **Nothing has been built or measured,** and nobody else has checked this trial. Revision 3 on the bench tests the circuit, but not these smaller parts.
- The points of revision 3 stay: contacts of 0.27 mm for the compass, no nickel finish, the airspeed sensor only once through the oven.

The KiCad files and the scripts are not in this repository. They are in the project files, under `small-board/trial-front-17x22`.
