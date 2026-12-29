# Working on AI Glider

Rules for everyone who changes this repository, people and AI agents alike. What the glider is and why it is built this way is in the [README](README.md) and in [`Design/`](Design/).

**The C and C++ code follows the layout rules below. The naming rules hold in `sim/`, `supervisor/` and `flight/`;** the other folders still have their old names. Python follows neither its layout nor its line length yet. Until a file is converted:

- A new file follows them.
- In an existing file, use the names and, in Python, the layout of the code around your change. Do not rename along the way.
- Format every C and C++ file you change.
- Converting a file is a change of its own, without any change in behaviour.

## What runs where

| Folder | Language | Runs on |
| --- | --- | --- |
| `supervisor/` | C17 | Board 1, and the PC for its tests. `supervisor/target/` only on board 1 |
| `flight/` | C17 | Board 2, and inside the simulator |
| `vision/` | C17 | The vision chip, and inside the simulator. `vision/training/` is Python for the PC |
| `sim/` | C17 | PC: the flight model |
| `simulator/` | C++20 | PC. The window needs Windows and Direct3D 12; the rest and the tests also build on Linux |
| `sizing/` | Python | PC: estimates |

- **`flight/`, `vision/` and `supervisor/` are the software that will fly.** They use no dependencies, no memory allocation and no `double`. The simulator runs the same code, so never write a separate version for it.
- **`supervisor/` stays small.** Every other part may fail, this one may not. Its limits are in its [README](supervisor/README.md).
- **C headers must also compile as C++,** because the simulator includes them.
- **`simulator/realism-review-probes/` is a record.** It belongs to commit `b1a6712` and is not built. Do not format, rename or repair it.

## Names

[`.clang-tidy`](.clang-tidy) holds the exact settings and decides. They apply to C and C++ alike.

| Kind | Form | Example |
| --- | --- | --- |
| Type | `PascalCase` | `ControlConfig` |
| Function, method | `PascalCase` | `ControlUpdate()` |
| Parameter | `_camelCase` | `_motorAvailable` |
| Local variable | `camelCase` | `speedTarget` |
| Public field | `camelCase` | `cruiseSpeed` |
| Private or protected field | `m_camelCase` | `m_picture` |
| Static field that changes | `sm_camelCase` | `sm_count` |
| Global or static variable that changes | `g_camelCase` | `g_failures` |
| Constant | `UPPER_CASE` | `MAX_PITCH` |
| Value of an enum | `PascalCase` | `SensorAirspeed` |
| Macro | `UPPER_CASE` | `CHECK` |
| Namespace | `PascalCase` | `Recording` |

Names from a chip manual stay as they are there, such as the registers in `supervisor/target/registers.h`.

Before you choose a name, check three things that clang-tidy does not report:

- **C has one set of names for functions, types and enum values.** A function cannot be called `Vec3()` next to the type `Vec3`, so it is `MakeVec3()`.
- **A single word in capitals passes as `PascalCase`.** Write the enum value `Roll`, not `ROLL`.
- **`windows.h` replaces some names,** such as `CreateWindow`, `CreateFont` and `TEXT`.

## Layout

[`.clang-format`](.clang-format) decides for C and C++: 2 spaces, at most 140 characters, every brace on its own line, `float* value` instead of `float *value`. [`.editorconfig`](.editorconfig) covers the other files, for example 2 spaces and at most 120 characters in Python.

- **Formatting never reorders includes.** `windows.h` comes before the other Windows headers.
- **Line endings** are in [`.gitattributes`](.gitattributes). Git stores LF. Your working folder gets CRLF for C and C++, and LF for Python, shell scripts, YAML and Markdown.
- C headers use an include guard, C++ headers `#pragma once`.
- State the unit of a physical value in its comment: `float cruiseSpeed;  // m/s`.

## Build and test

```
cmake -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

Every compiler warning is an error. Fix the cause instead of silencing the warning.

[CI](.github/workflows/build.yml) does this on Linux and Windows. It also analyzes the C code, builds the firmware of the supervisor, compiles the flight and vision software for a Cortex-M7, and flies the demo. **CI does not check names or layout yet,** so run these yourself.

Layout of one file. The code was formatted with clang-format 23.1.7, and other versions can give a different result:

```
clang-format --dry-run --Werror path/to/file.c
```

Names, in a Visual Studio developer prompt. Use `/std:c17` for a C file:

```
clang-tidy --quiet simulator/src/camera.cpp -- --driver-mode=cl /std:c++20 /EHsc /DUNICODE /D_UNICODE /DNOMINMAX /DWIN32_LEAN_AND_MEAN /D_CRT_SECURE_NO_WARNINGS /Isim/include /Isupervisor/include /Iflight/include /Ivision/include /Isimulator/src
```

## Changes

- Keep a change to one subject, and leave other code alone.
- When behaviour changes, change its test and the README that describes it too.
- Numbers in the documents are measured. When a change affects one, measure it again or say that it is out of date.
- Do not commit build output.
- Say what you tested and what you did not. Nothing here has been proven in the air until someone flew it.
