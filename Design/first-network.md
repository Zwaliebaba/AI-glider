# The first vision network

27 December 2026 · Stefan

**Our first network recognises trees and bare trunks far enough away: on real pictures it recognised free-standing trunks between 20 and 41 m in 35 of 37 cases, and nearly every tree with leaves at a size that matches more than 200 m.** We had guessed that it would see half of the trees at 50 m, and that thin trunks would be unreliable. With the measured distances, the simulated glider hits a tree in 3 of 100 flights through a wood in calm air. The pictures come from a car, not from the air, and not from our own camera. So this shows that the network can do the job, not yet that it will do so in flight.

![What the network marks as an obstacle](first-network.png)

*Left what the camera sees, right in red what the network marks as an obstacle. It never saw this street during training. Pictures: [KITTI](https://www.cvlibs.net/datasets/kitti/), CC BY-NC-SA 3.0, edited.*

## How far it sees

The pictures were scaled so that a trunk is exactly as many pixels wide as in our own camera. A laser scanner on the car measured the distances. We tested on a street that the network never saw.

| Trunks with only ground beside them | Pictures of trunks | Different trunks | Recognised |
| --- | --- | --- | --- |
| 5 to 10 m | 177 | 30 | 99% |
| 10 to 20 m | 339 | 42 | 93% |
| 20 to 30 m | 24 | 16 | 96% |
| 30 to 41 m | 13 | 10 | 92% |

- **We need 30 m and design for 40 m.** Beyond 20 m the evidence is thin: 37 pictures of 22 trunks. Half of the trunks are thinner than 40 cm.
- **"Recognised"** means that it marks at least half of the lowest 80 cm, because the glider works out the distance from the foot. It marked bare ground next to those trunks in fewer than 1% of the cases, so this is not luck.
- **Further than 41 m we have no free-standing trunks.** With hedges, cars or houses behind them it recognised 98% up to 50 m, but there it marks the background anyway.
- **When it misses a trunk, it is mostly by a little.** It then marks about 40% of the foot instead of half. No trunk that we saw more than twice was missed every time.
- **Smaller pictures imitate more distance.** At 1 to 1.5 pixels wide, a 30 cm trunk at 50 to 80 m, it still marked 86%. But it then also marked bare ground in 13% of the cases, so we do not count on that.
- **Trees with leaves** were recognised in 98% of the cases at 4 to 6 pixels wide. A tree of 8 m has that width beyond 300 m. In the simulator we use 100 m, to stay on the safe side.
- **Thin posts** work too: of the posts of about 6 cm that stand free, it recognised 98% up to 10 m and 86% between 10 and 20 m.

## What this does not show

- **The view from above.** The car camera sits 1.65 m above the road. From 12 m the glider looks down on grass, and sees treetops from the side. Only our own pictures can test that.
- **Our own camera.** Its noise, sharpness and exposure differ.
- **Winter, low sun, fog and rain.** All pictures are from dry days with leaves on the trees. Bare branches were not tested.
- **Woods.** This is one town, Karlsruhe. The trunks in the table are 30 to 42 trees from one street.
- **False alarms in flight.** It marked 0.9% of the open ground within 40 m wrongly, spread over half of the pictures: mostly low plants, tall grass, and spots beside real objects or at the edge of the picture. The software ignores anything that stays 3 m below the glider, so most of this should do no harm, but we have not measured that.

## The network

It has the same kind of encoder as the [network that ST publishes](https://huggingface.co/STMicroelectronics/deeplab_v3) for the STM32N6, MobileNetV2 at half width, with a smaller decoder. It takes 320 × 320 pixels and marks 80 × 80 cells, as the simulator assumed. It has 0.5 million weights, against about 0.9 million for ST's network, which takes 41 ms. **We expect about the same speed, but have not run it on the chip.** ST's tools can tell; they need an account.

- **More pixels do not help yet.** A second version uses all 640 pixels of the camera instead of 320. It recognised trunks no better: 92% between 20 and 30 m.
- **Rounding to 8 bits costs something close by.** The STM32N6 only calculates with whole numbers. Beyond 20 m that makes no difference: 96% and 100%. Between 5 and 10 m it recognises 79% instead of 99%, at the same number of false alarms. The glider has such a tree on its map by then. Training with the rounding included usually solves this.

## What it means for avoiding trees

The simulator now uses 100 m for leaves and 50 m for bare trunks of 40 cm, and treats them separately. Before, it recognised a trunk whenever it saw the leaves. It also draws thin trunks without gaps now, as the network marks them.

| Flights that hit a tree, out of 100 | Calm | 3 m/s wind |
| --- | --- | --- |
| 10 trees per hectare | 3 | 15 |
| Same, with half the distances | 5 | 25 |
| Trunks bare up to 35% of the height | 16 | 36 |
| Same, but trunks recognised from only 10 m | 41 | 64 |
| Lens of 80° | 0 | 9 |
| Lens of 116° | 1 | 7 |

- **Recognising trunks matters for trees with high crowns.** It lowers the hits from 41 to 16. The rest has to come from the software that turns the picture into distances. The table shows the flights of 27 December 2026. A day later that software was improved, which lowers the 16 to 4: see [the present results](obstacle-avoidance.md#what-the-simulator-shows).
- **A wider lens looks better, not worse.** Our [earlier comparison](obstacle-avoidance.md) had an error: it made trees smaller twice, once in the picture and once in the recognition distance. Without it, a lens of 80° or more has fewer hits in wind.
- **Wind stays the weak point** with our present lens.

A few hits more or less is chance. All cases are in [Avoiding obstacles with one camera](obstacle-avoidance.md#what-the-simulator-shows).

## Next steps

1. **Our own pictures.** When the camera arrives, film trees on a meadow with the bench setup, from the ground and from a window or a pole at 5 to 12 m. A few hundred pictures are enough to repeat this measurement.
2. **Low trunks in software.** Teach the distance calculation that a trunk belongs to the leaves above it.
3. **The 116° camera as a spare.** ST sells it on the same plug, so trying it costs one module and no new board.

The programs are in [vision/training](../vision/training/README.md). KITTI and its labels may not be used commercially, and that may well hold for this network too.
