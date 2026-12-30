# Rules for our circuit boards

These rules hold for board 2 and every board after it. A board is not ready to order until each one is checked.

## Finish

**No gold finish with nickel (ENIG) on a board with the BMM350 compass.** Nickel is magnetic, and Bosch forbids it. Use OSP, and make the contacts for chips with solder balls larger than 0.25 mm, because JLCPCB makes smaller ones only with gold.

## Soldering

**A part that may be soldered only once goes on the side that is soldered last,** and the order says which side that is. The airspeed sensor SDP31 is such a part. It must not be washed either, so the order also says "no washing".

## Polarity and pin 1

JLCPCB held board 1 to ask which way round J10 goes. The board only had a short line near its pin 1 and nothing for its keying slot, and the order files did not say it either. The maker must be able to see the direction of every part without asking.

**On the board print**

- **Every part that can be turned the wrong way has a mark:** a triangle or dot at pin 1 of chips, modules and connectors, a **+** at electrolytic capacitors, and a bar at the cathode of diodes and lights.
- The mark lies outside the body of the part, so that it stays visible after assembly. It touches no pad and no other print, and it looks the same on every board.
- Connectors also have a **1** at pin 1. If the connector has a slot or key, its outline shows on which side that is.
- A connector that fits both ways round gets a printed mark that shows on which side the other half goes.
- Plugs that we use by hand have the name of each pin or its signal, also **+** and **−**.
- If there is no room, as on the small board, pin 1 still gets a dot. The rest goes on the assembly drawing.

**In the order files**

- An **assembly drawing** (PDF) shows every part with its name, its pin 1, + or cathode, and the slot side of connectors.
- A **direction table** lists every such part: name, part number, what is marked, on which side it lies in the drawing, and the page of the manufacturer's document that shows it.
- The order remark points to both and asks the maker to follow the drawing if its preview differs.

**Where the direction comes from**

- Pin 1, cathode and slot side come from the **manufacturer's drawing of the exact part number**, never from convention or from a library alone. If a drawing leaves it open, ask the manufacturer or choose another part.
- A replacement part gets the same check again. Two brands can mark the same package differently, and lights especially.

**Before ordering**

1. A script compares the board with the direction table and stops if a part or its mark is missing.
2. Compare every part in the table with the maker's placement preview.
3. Look at the first finished board before it gets power.
