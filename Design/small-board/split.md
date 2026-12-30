# One board or two: a front and a back board

29 December 2026 · for Stefan

**Decided on 29 December: split, and the GPS stays in the back.** The drawings of the [small board](README.md) and of [board 2 with its front board](../board2-flight-vision/README.md#front-board) now follow this page. Nothing is ordered.

**Splitting is a good idea, but not because it makes the small board easier to draw. It hardly does.** It is worth doing because the compass gets away from the motor wires and the airspeed sensor sits where the air is. **The GPS should stay in the back:** if it sits in front and the cable comes loose, the glider can no longer fly itself.

The outline of the front board waits until the nose is [measured](../measurements.md).

![Both boards at the same scale](split.png)

## Which part goes where

| Part | Place | Why |
| --- | --- | --- |
| Camera | Front | Has to look out of the nose; it already had a small board of its own there |
| Airspeed sensor | Front | Short hose to undisturbed air |
| Compass | Front | Behind the servos it would sit beside the motor wires and the two moving steel wires of the tail |
| GPS receiver | **Back** | See [if the cable comes loose](#if-the-cable-comes-loose) |
| GPS antenna | On its own thin cable, on top, facing the sky | Away from the fast camera signals, whichever board the receiver is on |
| Motion sensor, height sensor | Back | Near the balance point, and still there if the cable fails |
| Three processors, power supplies, plugs | Back | |

**How much the compass gains, by calculation:** motor wires with 5 A, 2 mm apart, at 1 cm from the compass disturb it by about as much as the horizontal part of the Earth's field, so the heading can be tens of degrees wrong. At 3 cm that is about 7 degrees, at 5 cm about 2. In front, the battery and its wires are the nearest source. They must run backwards, twisted together, and stay at least 3 cm from the front board. What the battery itself does to the compass has to be measured.

**The front board** then measures about 17 × 22 mm, against 17 × 21 mm for the camera board we had. A trial placement holds all its parts, and the routing program drew all but a few of its connections. There is no room for screw holes at this size, so the one for the bench is 7 mm longer. In that layout every connection is drawn. **On 30 December three larger capacitors were added for the camera.** With a smaller cable plug and smaller regulators [22 mm still works](front-board.md), now with every connection drawn.

## Does the back board get easier to draw?

Hardly. We let the routing program draw each version with the same rules, on six layers, in one round. The numbers are connections that stayed open, so fewer is better.

| Back board | Connections in total | 35 mm long | 38 mm | 42 mm | 48 mm |
| --- | --- | --- | --- | --- | --- |
| One board, as it was | 522 | 120, 128, 134 | 88, 114 | 105 | 95 |
| **Airspeed and compass in front** | 502 | 114, 117 | 103, 108 | 80, 107 | 84, 87 |
| GPS receiver in front too | 486 | 112, 115 | | | |
| GPS receiver as a third small unit | 490 | 115 | | | |

Each number is one arrangement of the parts; all boards are 22 mm wide. On the 35 mm board the split leaves about 115 open instead of about 127. As a share that is 23% instead of 24%, because there are also fewer connections to draw.

- **Chance plays a large part.** Two arrangements of the same board differ by up to 27 connections. The gain from splitting is smaller than that.
- **Taking the GPS out as well does not help**, although it frees much more room: the parts then cover 46% of the board instead of 54%.
- **A longer board helps somewhat more, but does not solve it either.** Even a board of 48 mm keeps more than 80 connections open.
- **The cause is the holes, not the room.** Most open connections end at the vision chip, the flight processor and the two flat-cable plugs, whose contacts are very close together, and most are ground or supply. An ordinary hole takes too much space between such contacts.

**Outdated since 30 December: ordinary holes do work, on 45 × 22 mm.** [New trials](README.md#does-it-fit) drew every connection once the small parts no longer blocked the holes under the processors. Laser-drilled holes are not needed, and Stefan does not want them. The numbers above only compare the versions with each other.

## The cable

A flat cable with 20 contacts, 0.5 mm apart and 10.5 mm wide, instead of the 14 of the camera cable. Such cables are sold ready-made in [152 mm](https://uk.rs-online.com/web/p/ffc-cables/1631697/); we still have to confirm on which side their contacts are. It lies flat on the floor, under the battery and past the servos. The gap between the two foam tabs is about 10 mm, so a little foam may have to go.

| Contact | Signal | Contact | Signal |
| --- | --- | --- | --- |
| 1 | Ground | 20 | Ground |
| 2, 3 | Camera clock | 19, 18 | Camera picture |
| 4 | Ground | 17 | Ground |
| 5, 6 | Camera settings (clock), camera power on | 16, 15 | Camera settings (data), camera reset |
| 7 | Ground | 14 | Ground |
| 8 | Sensors, clock | 13 | Sensors, data |
| 9 | 2.8 V for the sensors | 12 | 2.8 V for the sensors |
| 10 | Cell | 11 | Cell |

**A cable that is turned round should do no damage.** Each supply, each ground and each fast camera line then meets one of its own kind, which a script checked. The first version of this page claimed the same, but wrongly: 1.8 V then reached camera lines of the vision chip that stand at most 1.35 V. A review found that, and we changed the order.

**A bridge between contacts 9 and 10 or 11 and 12 does do damage:** the compass then gets the cell's voltage. No contact is free to separate them, so [measure this first](../board2-flight-vision/README.md#order-of-testing).

**A short in the cable does not take the flight computer down.** The sensors in front get their own small regulator on the back board, straight from the cell. It limits a short to [0.87 A at most](https://www.ti.com/lit/gpn/tlv755p). First it hung behind the flight computer's limiter, which could then have switched off too. The flight computer can switch these sensors off and on, which restarts a sensor that hangs.

**Airspeed and compass share one bus, the height sensor keeps its own.** Before, the compass shared with the height sensor. A sensor that blocks the bus in front can now silence airspeed and compass together, but nothing in the back.

## If the cable comes loose

We let the simulator lose the cable in the middle of a flight: 8 flights each at 2, 3 and 4 m/s of wind, followed for 150 seconds. It flew the 50 cm model, because the Ranger 600 is not in the simulator yet.

| Lost at once | On a route | Straight on without a route |
| --- | --- | --- |
| Camera, airspeed, compass | **24 of 24 fly on** | **24 of 24 fly on.** Before the repair 15, and 9 crashed |
| The same and the GPS | **0 of 24: the motor stops and it circles down** | 0 of 24, the same |
| Only airspeed, for comparison | 24 of 24 fly on | 24 of 24 fly on. Before the repair 18, and 6 crashed |

- **With the GPS in front, one loose plug always ends the flight.** Without GPS and airspeed the software does not know its speed, so it gives up on purpose.
- **The crashes on a straight line came from the flight software, not from the split.** Without the airspeed sensor its estimate of the wind drifted. That was [repaired](https://github.com/Zwaliebaba/AI-glider/pull/27) on 29 December, and we flew all cases again with it.
- **A cable that is loose before the start is noticed.** The glider does not start without a compass.
- Around trees the glider is blind after such a loss. It climbs to 40 m, as in fog.

## Weight

About 0.3 g more than before: 0.2 g for the wider cable, the rest for a slightly larger front board and one regulator. That is calculated, not weighed. The reserve is 6 g.

## What changed on board 2

Board 2 is not ordered, so this cost only drawing work. Points 1 to 4 are drawn, point 5 is not written yet:

1. The camera board becomes the front board, with airspeed sensor and compass.
2. The camera plug grows from 14 to 20 contacts, in the order above.
3. The airspeed sensor, the compass and its 1.8 V regulator leave the main board. The plug for the larger airspeed sensor stays, and now also hangs on the switched supply.
4. One regulator with an on/off line to pin PD7 of the flight processor, which is free on both boards, is added.
5. The software reads the compass on the airspeed bus and switches the front sensors off and on when they are silent.

GPS, processors and power stay as they are. Board 2 can then show what a study cannot: pull the cable while everything runs, and hold the front board near battery and motor wires at full power.

## Not checked

- The layout of the back board for the glider. It is a trial placement, without room for noise or heat.
- The hose adapter for the airspeed sensor.
- Camera signals over the longer flat cable. ST allows 203 mm for the whole way, boards included, so the cable must be the one of 152 mm.
- Whether the back board fits behind the servos.
