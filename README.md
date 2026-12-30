# AI Glider

A 60 cm powered glider that follows waypoints and uses onboard vision, with our own electronics and flight software.

| Folder | Contents |
| --- | --- |
| `Design/` | [Project plan](Design/glider-design.md), [aircraft design](Design/small-glider.md), [design of board 2](Design/board2-flight-vision/README.md) and circuit board drawings |
| `sizing/` | First-order mass, speed and endurance estimates (`python3 sizing/sizing.py`) |
| `sizing/ranger_layout.py` | Where every part sits in the Ranger 600: its balance and the [drawings](Design/ranger-layout.md) |
| `sizing/obstacle.py` | How far ahead the camera must see an obstacle, and what it can recognise there |
| `sim/` | Flight model of a 50 cm glider, which stands in for the Ranger 600, and of the larger EasyStar 3 for comparison, in C17 without dependencies |
| `simulator/` | [Windows simulator](simulator/README.md) in C++ and Direct3D 12: fly the glider with your own transmitter |
| `flight/` | [Flight software](flight/README.md) for board 2: holds bank, height and speed, flies a route and goes around trees. Flies in the simulator already |
| `vision/` | Software for the vision chip: turns the marked picture into distances. `vision/training/` trains the neural network and [measures how far it sees](Design/first-network.md) |
| `supervisor/` | [Software for board 1](supervisor/README.md), which decides who controls the glider |

## Build and test

Needs CMake 3.21 and a C17 and C++20 compiler. On Windows, use a Visual Studio developer prompt or open the folder in Visual Studio.

```
cmake -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

`glide` flies the 50 cm model with fixed controls and prints the trajectory as CSV:

```
glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
```
