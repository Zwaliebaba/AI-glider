# AI Glider

An 80 cm powered glider that follows waypoints and uses onboard vision, with our own electronics and flight software.

| Folder | Contents |
| --- | --- |
| `sizing/` | First-order mass, speed and endurance estimates (`python3 sizing/sizing.py`) |
| `sim/` | Flight model of the 80 cm glider, in C++20 without dependencies |

## Build and test

Needs CMake 3.20 and a C++20 compiler. On Windows, use a Visual Studio developer prompt or open the folder in Visual Studio.

```
cmake -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

`glide` flies the model with fixed controls and prints the trajectory as CSV:

```
glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
```
