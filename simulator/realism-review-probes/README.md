# Probes behind the realism review

These are the programs behind the numbers in [simulator-realism.md](../../Design/simulator-realism.md). They are a record, not part of the build: nothing here is compiled by CMake or checked by CI.

They were written against commit `b1a6712`. Several folders hold patched copies of `aircraft.c`, `flight.cpp` and `sensors.cpp` from that commit, so they go stale as soon as those files change. Check that commit out to reproduce a number.

| Folder | Who | Start with |
| --- | --- | --- |
| `briefs/` | What every agent was given: the shared context, six briefs, the three claim lists and the verifiers' instructions | `shared.md` |
| `V1/` | Verifier of the flight model | `aircraft_v.c`, `v1_vlm.py`, `q02_bankloop.py` |
| `V2/` | Verifier of wind, ground, sensors and timing | `src/`, `c1_fallback.cpp`, `c7_faults.cpp`, `c10_delay.cpp` |
| `V3/` | Verifier of engine, cockpit and uncertainty | `c1_patched.cpp`, `c2/`, `f6/` |
| `A/` | Aerodynamics and propulsion | `vlm.py`, `p07_prop.c` |
| `B/` | Flight dynamics | `p02_modes.py`, `p10_sensitivity.py` |
| `C/` | Atmosphere, ground and launch | `fallback_wind.cpp`, `tailwind.cpp` |
| `D/` | Sensors, servos and links | `src/inject.h`, `probe_*.cpp` |
| `E/` | Engine and cockpit | `run_repro.sh`, `delay.cpp` |
| `F/` | Validation and uncertainty | `params.py`, `ol.c`, `cl.cpp` |

Each folder has a `report.md`. Its last part lists every command that was run and the output lines the findings rely on. The report's numbers are the verifiers'; where a specialist's number differs, the verifier's stands.

## Running one

The probes need Linux, gcc, g++ and Python 3 with numpy. They expect to live in a work folder that also holds a build of the repository. Two placeholder paths stand for that folder and for the repository: `/work/realism-review` and `/work/AI-glider`.

From the repository root:

```bash
WORK=$HOME/realism-review
```

```bash
mkdir -p "$WORK" && cp -r simulator/realism-review-probes/. "$WORK"
```

```bash
grep -rlZ -e /work/realism-review -e /work/AI-glider "$WORK" | xargs -0 sed -i -e "s#/work/realism-review#$WORK#g" -e "s#/work/AI-glider#$PWD#g"
```

```bash
cmake -S . -B "$WORK/build" && cmake --build "$WORK/build" -j4
```

Then, for example:

```bash
sh "$WORK/V1/build.sh" && cd "$WORK/V1" && ./v_autopilot_test | tail -1
```

That is the stock test on the verifier's copy of the flight model with every switch off, and prints `0 failures`. With the battery at end of charge it prints `2 failures`:

```bash
V_T0S=0.72 V_V0S=0.84 ./v_autopilot_test | tail -1
```

The build scripts of `V2` and `V3` take the probe as an argument. The fallback in wind, which prints `landed 10/20` for the 50 cm glider at 4 m/s:

```bash
cd "$WORK/V2" && bash build.sh c1_fallback.cpp && ./c1_fallback 20
```

On 26 December 2026 these steps were followed in an empty folder, and one probe from each of `V1`, `V2` and `V3` gave the numbers in the report. The specialists' folders were not re-run from this copy.

## What is not here

- **Outputs.** The raw output files (6 MB) are left out. Running a probe writes them again.
- **Third-party files.** The copies of JSBSim, TurbSim, PX4 and ArduPilot sources that agents opened are not included; the reports of C and D name the files. Specialist A's section polars need the `neuralfoil` package.
- **Windows.** Nothing here was run with MSVC or against the Direct3D cockpit.

One known flaw: `E/delay.cpp` does not reset its largest-bank variable between seeds. That produced "60 ms more loses 4 of 5 flights", which the verifier refuted.
