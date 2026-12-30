# Avoiding obstacles with one camera

25 December 2026, updated 30 December · Stefan

**The glider can probably learn to turn away from trees and buildings with one forward camera, but not from bare branches, power lines or masts.** In the simulator it does, with the code meant for the real chips and an imitated neural network. It has to recognise an obstacle about 30 m ahead; we design for 40 m. Stefan chose this as the first job for the vision system on 25 December 2026.

It protects low flights only. The best protection against obstacles stays flying above them: at 40 m there are few trees or houses left in the way. The pilot keeps watching the aircraft and can always take over, because the camera never replaces that duty.

## How far ahead it must see

The Ranger 600 needs 21 m in calm air and 30 m with 3 m/s of wind from behind:

| | Ranger 600 | Larger glider, 1.4 m, for comparison |
| --- | --- | --- |
| Cruise speed (estimate) | 6.4 m/s | 8.4 m/s |
| Turn radius at 30° of bank | 7 m | 13 m |
| Distance needed, calm | 21 m | 29 m |
| Distance needed, 3 m/s from behind | 30 m | 40 m |
| We design for | 40 m | 50 m |

This counts 0.4 s to be sure of what it sees, about 1 s to roll into the turn, a turn of 90° and 5 m to spare. At 45° of bank the Ranger would need about 5 m less, but it then stalls at 19% above its normal stall speed instead of 7%. So 30° it is.

## One camera is enough

- **Two cameras do not work at this size.** With 3 cm between them in the nose, the distance at 30 m is off by about 15 m. In the wing, 40 cm apart, a wing that twists by 0.1° already adds an error of 4 m, and foam wings twist more.
- **The ground gives the distance.** The flight computer knows its height and where the horizon is in the picture. An obstacle stands on the ground, so the lower its foot is in the picture, the closer it is.
- **The horizon gives the height.** Whatever sticks out above it is taller than the height we fly at.
- **Growth in the picture is only a reserve.** We first wanted to use that. But a tree 40 m ahead becomes only about 4 pixels wider in half a second, about as much as the error we expect in its edges.

The camera needs a view of about 65° across the width of the picture, a global shutter and no colour. Makers often state the diagonal instead, which is about 80° for this view. We use the [VD55G0](https://www.st.com/resource/en/datasheet/vd55g0.pdf): 644 × 604 pixels, 63° across, up to 185 pictures per second. Its successor VD55G1 (804 × 704 pixels) fits the same plug, but the module with the right lens is not in stock.

**Start with 63°, but a wider lens may be better.** A wider lens shows more to the side, but with the same 320 pixels every tree becomes smaller. With the distances that we [measured with our first network](first-network.md), it gains more than it costs: in 3 m/s of wind the glider hit a tree in 2 of 100 flights with 116°, against 17 with ours. An earlier version of this page said the opposite, because of an error in the simulation. ST sells the camera with [116° across](https://www.st.com/resource/en/data_brief/cam-55g0.pdf) on the same plug, so we can try it later without another board. A view of 80° can be cut out of its picture.

**63° is the minimum.** With 3 m/s of wind from the side, the Ranger 600 flies 28° away from where its nose points. The picture shows 31.5° to each side, so the place we fly to just stays in view. At more than 3.3 m/s from the side, the Ranger drifts out of its own picture. The network must get the full width: cutting the picture square leaves only 30° to each side.

## What it does with the picture

1. The vision chip marks each part of the picture as sky, ground or obstacle, about 20 times per second.
2. It looks in 40 directions for the nearest obstacle at our height, and works out the distance from its foot. The crown beside a trunk gets the distance of that trunk.
3. It sends only that to the flight computer: 40 distances per picture.
4. The flight computer puts them on a map that moves along with the glider. It needs that memory, because a turn takes a tree out of the picture within a second.
5. It tries turns on that map and takes the one with the most room. If everything ahead is blocked, it turns back.
6. The supervisor and the pilot stay above all of this.

ST publishes a ready-made network of this kind that handles [320 × 320 pixels in 41 ms](https://huggingface.co/STMicroelectronics/deeplab_v3) on the STM32N6, or 24 pictures per second, without extra memory chips. Our [first network](first-network.md) is of the same kind. We must train it again with our own pictures from the air.

## What the simulator shows

**In calm air it hit a tree in 2 of 100 flights through a wood, against 97 of 100 without the camera. In 3 m/s of wind it still hit one in 17 of 100.** Each flight lasts 3 minutes or until it hits something, 12 m high between random trees of 12 to 18 m. A few hits more or less is chance. That is much harder than the row of trees of our tests.

| Flights that hit a tree, out of 100 | Calm | 3 m/s wind |
| --- | --- | --- |
| Row of trees straight ahead | 0 | 0 |
| Open field | 0 | 0 |
| 5 trees per hectare | 0 | 3 |
| 10 trees per hectare | 2 | 17 |
| 10 trees per hectare, without camera | 97 | 96 |
| Lens of 80°, same number of pixels | 1 | 4 |
| Lens of 116°, same number of pixels | 1 | 2 |
| Trees and trunks recognised from half as far | 5 | 14 |
| Ground 2 m higher than the glider thinks | 5 | 20 |
| Bare trunks up to 35% of the height, instead of 20% | 4 | 18 |
| 5 pictures per second instead of 20 | 5 | 19 |
| Six times as many trees overlooked | 2 | 9 |
| Masts of 30 cm | 20 | 27 |

- **Board 2 does not have to change for this.** The camera, the plug and the vision chip can stay.
- **Wind is the first weak point.** The place it flies to then lies near the edge of the picture. Fly low between trees only in calm air.
- **Trees with high crowns are no longer worse than others in calm air.** Beside the trunk only the crown is in the way, and it seemed two to three times further away than it is. Since 28 December 2026 whatever hangs together with a trunk counts as being as close as that trunk, up to 5 m to each side. In 200 woods that lowered the hits from 35 to 9 in calm air, and from 82 to 43 in 3 m/s of wind. In the normal wood they went from 5 to 7 and from 33 to 24. It only works if the network marks the trunk: if it does so only from 10 m, 30 of 100 flights still hit a tree in calm air.
- **An error of 2 m in the height already matters.** The distance follows from the height, and air pressure changes during a flight. A hill has the same effect.
- **It banks 17° while the way is free,** because a steeper turn leads into a part that the camera has not shown yet. To get out of the way of a tree it still banks 30°.
- **Speed of the network matters less.** With a quarter of the pictures it still gets through most woods.
- **An answer that comes 20 ms later costs nothing.** Since 30 December 2026 the flight computer spreads its search for a way around over five steps of 5 ms, because all of it does not fit in one. In 600 woods the hits went from 74 to 66: from 7 to 3 in calm air, from 24 to 20 in 3 m/s of wind, and 43 both times with high crowns in that wind. That difference can be chance. The table above is from before this change.
- **It misses waypoints.** In 3 minutes it reached 4 of them in the wood, against 6 in an open field.

**This does not show that it works in the air.** The simulator draws what a trained network should find. It recognises half of all trees at 100 m and half of all bare trunks at 50 m. Those distances follow from [our first network](first-network.md), measured on pictures from a car. The mistakes are still guesses: it overlooks one in ten at that distance, and draws rough edges. The ground is flat, and trees have leaves from 20% of their height.

The program [`obstacle_study`](../simulator/tests/obstacle_study.cpp) repeats these flights. In the [simulator](../simulator/README.md#between-the-trees), key O shows them.

## What it will not see

| At 30 m | Width given to the network | Seen? |
| --- | --- | --- |
| Tree, 8 m wide | 70 pixels | Yes |
| Bare trunk, 30 cm | 2.6 pixels | Yes, in most pictures |
| Branch, 5 cm | 0.4 pixels | No |
| Power line, 2 cm | 0.2 pixels | No |

- **Winter trees are the hard case.** In [earlier flights through a forest](https://arxiv.org/pdf/1211.1690) with a camera drone at only 1.5 m/s, 32% of the failures came from branches and leaves and 29% from too narrow a view.
- **Low sun, fog and dusk** make the picture useless. The vision system must then say that it cannot see, and the aircraft climbs or returns.
- **Slopes and hedges.** On a slope the distance is wrong. An obstacle whose foot hides behind another one seems further away than it is.
- **Obstacles from the side** stay outside the view during a turn, unless they are on the map already.
- **It is not a solved problem.** A [recent study for small fixed-wing aircraft](https://www.mdpi.com/2504-446X/10/5/345) reached 82% success, only in simulation and on a far larger computer.

Known power lines and masts therefore go on the map as forbidden zones.

## Which chip

**We stay with the STM32N6.** The Alif Ensemble E3 was the one serious alternative. On 26 December 2026 it lost the [comparison for board 2](board2-flight-vision/README.md#stm32n6-or-alif-ensemble-e3): it is probably too slow for our network and hard to buy.

| | STM32N6 | Alif Ensemble E3 or E7 | Renesas RA8P1 | Himax HX6538 |
| --- | --- | --- | --- | --- |
| Neural processor | 600 billion operations per second | [250 billion](https://alifsemi.com/ensemble-e7-series/) | [256 billion](https://www.renesas.com/en/products/ra8p1) | Smaller |
| Package | 8 × 8 mm, or 6 × 6 mm | Size not found | 11 × 11 mm | [8 × 12 mm](https://www.digikey.com/en/products/detail/himax/HX6538-A06TDFG/22492695) |
| Program memory on the chip | None | 5.5 MB | 1 MB | None |
| Working memory | 4.2 MB | 13.5 MB | 2 MB | 2.5 MB |
| Power, complete camera board | [below 0.75 W](https://www.cnx-software.com/2025/03/17/micropython-openmv-n6-and-ae3-ai-cameras-run-on-battery-for-years/) | [0.25 W (E3)](https://www.cnx-software.com/2025/03/17/micropython-openmv-n6-and-ae3-ai-cameras-run-on-battery-for-years/) | Not found | Not found |
| Supply | In stock | Sold by Arrow and Mouser, stock not confirmed | Not checked | None in stock |

- **For the STM32N6:** more computing power, published networks with measured speeds, the same tools as our other two processors, and thousands in stock at [Mouser](https://www.mouser.com/en/ProductDetail/STMicroelectronics/STM32N657A0H3Q?qs=a2MtRaTmNOS%2B67%2F1bhnvkQ%3D%3D) in the 6 × 6 mm version. The 8 × 8 mm version for the small board is [in stock at Mouser and Newark](https://www.findchips.com/search/STM32N657Z0H3Q) as well.
- **For the Alif:** it uses less energy. In an [independent test](https://arxiv.org/pdf/2611.03392) the E7 needed two to three times less per picture. At 0.25 W instead of 0.75 W, the Ranger would fly an estimated 46 to 78 minutes instead of 41 to 64. It also needs no separate program memory.
- **Against the Alif:** we would learn a second set of tools, and the maker was [taken over by Analog Devices](https://www.vlsi.kr/en/adi-alif-acquisition-flash-en/) in November 2026.
- **The others drop out.** The RA8P1 and HX6538 are larger and have less memory.

JLCPCB does not keep these chips itself, but can [order them from other distributors](https://jlcpcb.com/help/article/how-to-use-jlcpcb-global-sourcing-parts-service), which usually takes 9 to 20 working days.

## How we test it without crashing

1. **On the ground.** Film trees and buildings on foot and by bicycle, train the network and measure from what distance it recognises them. The camera then sits lower than in flight, so false alarms in the air can still differ.
2. **As a passenger.** The Ranger 600 flies by hand with the small board, and the vision system only records what it would have done.
3. **Against virtual trees.** At 60 m height the flight computer gets invented obstacles and has to turn away from them. This tests the whole turn with nothing to hit.
4. **Against a real row of trees.** The pilot flies towards it and takes over at 30 m if the aircraft has not turned.

Done when: the aircraft turns away from the row of trees in 20 out of 20 approaches, and gives at most one false alarm in 30 minutes over open ground.

The distances come from [obstacle.py](../sizing/obstacle.py). Speeds are estimates until we have flown.
