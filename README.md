# AI Glider

An 80 cm powered glider that follows waypoints and uses onboard vision, with our own electronics and flight software.

| Folder | Contents |
| --- | --- |
| `Design/` | [Design plan](Design/glider-design.md), a [50 cm version](Design/glider-50cm.md) and circuit board drawings |
| `sizing/` | First-order mass, speed and endurance estimates (`python3 sizing/sizing.py`) |
| `sim/` | Flight model of the 80 cm and 50 cm gliders, in C17 without dependencies |
| `simulator/` | [Windows simulator](simulator/README.md) in C++ and Direct3D 12: fly the glider with your own transmitter |
| `supervisor/` | [Software for board 1](supervisor/README.md), which decides who controls the glider |

## Build and test

Needs CMake 3.21 and a C17 and C++20 compiler. On Windows, use a Visual Studio developer prompt or open the folder in Visual Studio.

```
cmake -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

`glide` flies the model with fixed controls and prints the trajectory as CSV:

```
glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
```
