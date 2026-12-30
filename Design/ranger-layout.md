# Where every part sits in the Ranger 600

30 December 2026 · for Stefan

**The battery goes in the middle, on its edge, with its rear end at the wing. The back board goes behind it, under the wing, and comes out through a lid in the belly.** The wing then stays glued on. This is a proposal: nothing is cut, and most numbers below are assumed or were read from photos.

![Top and side view to scale](ranger-layout.png)

[ranger-layout.pdf](ranger-layout.pdf) is the same drawing at 1:1. Print it on A4 without scaling, check the line of 50 mm, and hold it against the aircraft. All distances are from the front edge of the wing at the body, forwards is positive. The drawing and the balance come from the same numbers in [ranger_layout.py](../sizing/ranger_layout.py).

| Part | From, to (mm) | Notes |
| --- | --- | --- |
| Camera and front board, 26 × 17 mm | +88 to +105 | Upright. The nose is cut off at +107, otherwise its foam blocks the view of 63° |
| Battery, 56 × 26 × 8 mm | +5 to +61 | On its edge, out through the hatch |
| Receiver, [30 × 15 × 5 mm, 3 g](https://radiomasterrc.com/collections/er-series-receivers/products/er4-2-4ghz-elrs-pwm-receiver) | +10 to +40 | On the right wall, beside the battery |
| Flat cable, 152 mm | +88 to −5 | Along the left wall. About 95 mm is needed, the rest is folded |
| Back board, 45 × 22 mm | −5 to −50 | On the floor under the wing |
| Two tail servos | −58 to −74 | Behind the board, so the steel wires no longer run past it |
| GPS antenna | −22 to −40 | On top of the right wing, 24 mm or more from the middle |
| Motor controller | −62 to −78 | In the hump, close to the motor |

## The battery cannot go in front

**With the battery in the nose, as we first proposed, the aircraft balances about 13 mm too far forward.** Our battery weighs 22 g, the original one about 10 g. If nothing else changed, it would have to sit at less than half the distance from the balance point.

| | Balance point behind the front edge of the wing |
| --- | --- |
| As sold, assumed | 26 mm |
| As drawn | 25 mm |
| Battery in front (middle at +68) and tail servos in the old place | 12 mm |

- **The middle of the battery belongs at about +30 mm.** When all assumed masses vary by 20%, all places by 6 mm and the balance point by 5 mm, 8 of 10 cases lie between +20 and +41 mm. The drawing has it at +33 mm.
- **Forwards there is room to adjust, backwards hardly.** Moving the battery 10 mm moves the balance 2.6 mm. If the nose stays too heavy, 1 g at the tail moves the balance 4 mm back.
- **A heavier motor helps.** With one of 8 g instead of 5 g the battery moves 12 mm forwards.
- Total mass comes to 83 g of the planned 85 g. Of the reserve of 6 g only about 2 g is left.

## Why the battery stands on its edge

Flat it is 26 mm wide, about as wide as the body inside, and the two foam tabs leave only about 10 mm to lift it out. On its edge it is 8 mm wide and passes between the tabs. The hatch rim is about 30 mm above the floor, so 26 mm fits below it. Beside it there is room for the receiver, the cable and the wires.

## Opening the body without glue

![A lid in the belly, or a wing with rubber bands](ranger-opening.png)

| | A. Lid in the belly | B. Wing with rubber bands |
| --- | --- | --- |
| Reaches | Back board, tail servos | The same, and the aileron servo |
| To unplug each time | Nothing | Motor supply, motor signal, aileron servo, GPS antenna |
| Carries the lift | The original glue joint | The bands |
| Can shift between flights | Nothing that matters | The angle of the wing, so check it before each flight |
| In a crash | The wing breaks out of the glue | The wing slides off, which often saves it |
| To make | Cut a lid of 78 × 26 mm, tape hinge in front, magnets or tape behind, two carbon strips of 3 × 0.5 mm along the cut (0.7 g) | Cut the wing loose along its seam, four rod stubs in plywood plates, plugs in three cables |

**Advice: A.** The battery comes out through the hatch in both cases, so opening the body is only needed for the board and the servos. A lid does that with one cut in a place that carries little load, and it leaves the wing alone. The drawn lid starts behind the bump on the belly, which touches the ground first.

**The wing appears to be one part with the motor hump.** The photos show a seam across the back just behind the front edge of the wing, and none between wing and hump or along the middle of the hump. If that is right, taking off the wing also takes the motor and its wires.

**If the wing does come off:**

- Four stubs of 3 mm carbon rod, each in a plywood plate of about 14 × 12 mm. In bare foam such a rod slowly tears out.
- A tight turn of 5 g pulls with about 4 N on the wing. Use bands that hold it with at least 8 N together, half on each side of the hump.
- Glue a block of foam against the front and rear edge of the seat, so the wing always returns to the same place.
- If the wing turns out to be two halves, first glue them together over a carbon rod of 3 mm and 200 mm long. At 5 g such a rod carries the bending on its own (about 100 MPa, calculated).

## Measure first

These five make the drawing reliable. Use the aircraft that stays whole, with its original battery in place. Nothing has to be cut.

1. **Weight:** ready to fly, and the battery alone.
2. **Balance point:** how many millimetres behind the front edge of the wing, at the body, it hangs level on two fingertips.
3. **Battery box of 56 × 26 × 8 mm:** does it pass between the tabs on its edge, and stand on the floor in front of the original board? How far does it stick out above the rim?
4. **Width and height of the opening towards the wing,** at the rear end of the hatch, and how far a skewer goes in from there.
5. **Outside width and height of the nose** at 92 mm in front of the wing. The front board is drawn here at 26 mm and the body there is about 29 mm high, by photo. A [trial](small-board/front-board.md) shows that the board can be 22 mm high, and 20 mm if it must.

## Not certain

- **The space under the wing.** Nobody has seen it. The aircraft that gets cut will show it: cut a small window in the belly first, then the whole lid.
- **The compass is 31 mm from the battery,** and our limit is 30 mm. The battery wires must leave at the rear end.
- **Stiffness of the body with a lid,** and whether the tape holds in a landing: try it with a dummy weight before the electronics go in.
- **The GPS antenna** is not chosen. Many small ones need a few centimetres of metal foil below them.
- **Heat.** The existing hole in the floor, about 75 mm in front of the wing, may serve as an air inlet.
