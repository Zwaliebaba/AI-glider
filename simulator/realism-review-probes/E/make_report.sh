#!/bin/sh
# Assembles report.md: parts 1 to 5 (parts_1_5.md) and part 6, which lists every command with its recorded output.
here=$(cd "$(dirname "$0")" && pwd); cd "$here"
out() { echo; echo "Output (\`$1\`):"; echo; echo '```'; cat "$1"; echo '```'; echo; }
{
cat parts_1_5.md
cat <<'TEXT'

## 6. Probes

All sources, scripts and outputs are in `/work/realism-review/E/`. `$WORK` is
`/work/realism-review`, the repository is `/work/AI-glider`. Compile commands are run
from the repository root. Nothing was written inside the repository or inside `$WORK/build`.
Compilers: gcc and g++ 13.3.0, clang 18.1.3 as installed; libc++ 18 was added to the machine with
`apt-get update && apt-get install -y libc++-18-dev libc++abi-18-dev` for the library comparison of E3.
Every run took under three minutes on one thread. "The four libraries" are `$WORK/build/simulator/libglider_flight.a`,
`$WORK/build/sim/libglider_sim.a`, `$WORK/build/supervisor/libsupervisor_logic.a`, `$WORK/build/flight/libflight_software.a`.

Copies of repository sources, each made by a script that prints or allows the difference to be checked:

| Script | Makes | Difference from the repository |
| --- | --- | --- |
| `sh make_aircraft_x.sh /work/AI-glider` | `aircraft_x.c` | `derivative()` not static; one hook call after `coefficients()` |
| `sh make_seeds.sh /work/AI-glider` | `seeds.cpp` from `autopilot_test.cpp` | fixed seeds replaceable; every check printed; a driver instead of `main` |
| `python3 make_flight_x.py /work/AI-glider` | `x/flight.*`, `x/sensors.*` | knobs for delays, pulse latch, substeps, GNSS latency, a trace; defaults reproduce the original byte for byte (`cmp x_baseline.tsv seeds_holds_1_5.tsv`) |
| `python3 make_fixed.py /work/AI-glider` | `fixed/flight.*`, `fixed/sensors.*` | the remedy of E3: `portable_normal` and sequenced draws |

### 6.1 Convergence of the integrator (Sound; E1)

```
gcc -std=c17 -O2 -Isim/include $WORK/E/conv.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/conv
$WORK/E/conv > $WORK/E/conv.out
```
Position, speed and attitude error against a reference at dt = 1/64 ms. The two "stall" blocks start exactly
level and show no convergence; 6.3 explains why.
TEXT
out conv.out
cat <<'TEXT'
### 6.2 Modes, margin to the stability limit, kinks crossed, twin flights (Sound; E1)

```
sh make_aircraft_x.sh /work/AI-glider
gcc -std=c17 -O2 -Isim/include -I$WORK/E $WORK/E/lin.c $WORK/E/aircraft_x.c -lm -o $WORK/E/lin
$WORK/E/lin > $WORK/E/lin.raw && python3 $WORK/E/eig.py $WORK/E/lin.raw > $WORK/E/lin.out
# RK4 limit on the negative real axis: bisection of |1 + z + z^2/2 + z^3/6 + z^4/24| = 1 between -3 and -2 (the python lines in make_report.sh)
```
TEXT
python3 -c "
z=-2.0
lo,hi=-3.0,-2.0
f=lambda z: abs(1+z+z*z/2+z**3/6+z**4/24)-1
for _ in range(60):
    m=(lo+hi)/2
    if f(m)>0: lo=m
    else: hi=m
print('RK4 stability limit on the negative real axis, by bisection of |1+z+z^2/2+z^3/6+z^4/24| = 1: z = %.4f' % lo)
" > rk4_limit.out
out rk4_limit.out
out lin.out
cat <<'TEXT'
### 6.3 The stall under five builds and five step sizes (E1)

```
sh run_stall_repro.sh /work/AI-glider > stall_repro.out
```
Builds the unmodified `sim/src/aircraft.c` with gcc -O3, gcc -O0, gcc -O3 -mfma -ffp-contract=fast, clang -O3,
clang -O3 -mfma.
TEXT
out stall_repro.out
cat <<'TEXT'
### 6.4 The hands-off throw with a small bank and in gusts (E1)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/throw_flight.cpp \
    $WORK/build/simulator/libglider_flight.a $WORK/build/sim/libglider_sim.a $WORK/build/supervisor/libsupervisor_logic.a \
    $WORK/build/flight/libflight_software.a -lm -o $WORK/E/throw_flight && $WORK/E/throw_flight
gcc -std=c17 -O2 -Isim/include $WORK/E/throw_tilt.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/throw_tilt && $WORK/E/throw_tilt
```
`throw_flight` is the throw of `flight_test` through the prebuilt simulator library; the bank is set on the
glider in the hand before `launch()`. The wind rows change nothing but the seed and `set_wind`.
`throw_tilt` is the flight model alone from the moment of release.
TEXT
out throw_flight.out
out throw_tilt.out
cat <<'TEXT'
### 6.5 Order of work in one millisecond (E2)

```
python3 make_flight_x.py /work/AI-glider && sh run_x.sh /work/AI-glider $WORK && ./sched > sched.out
```
TEXT
out sched.out
cat <<'TEXT'
### 6.6 Delay tolerance of the autopilot loops (E2)

```
./delay 4 > delay_wind4.out;  ./delay 2 > delay_wind2.out          # pure extra delay on the autopilot's frames
(./delay 4 board; ./delay 2 board) > delay_board.out               # pulse latch 20 ms, pulse 2 ms, frames 3, 13, 23 ms late
for d in 0 10 20 40 50 60 80 120 200 300; do X_LINK=$d ./seeds_x holds 1 5 > x_link_$d.tsv; done   # summarised in x_link.out
X_PWM=20 X_DELAY=2 X_LINK=3 ./seeds_x holds 1 5 > x_real.tsv       # 0 of 600 checks failed
for e in 23 33 43 53; do X_PWM=20 X_DELAY=2 X_LINK=$e ./seeds_x holds 1 5 > x_board_$e.tsv; done   # x_board.out
./seeds_x holds 1 5 > x_baseline.tsv; cmp x_baseline.tsv seeds_holds_1_5.tsv                        # identical
```
TEXT
out delay_wind4.out
out delay_wind2.out
out delay_board.out
out x_link.out
out x_board.out
cat <<'TEXT'
### 6.7 Reproducibility across compilers and libraries (E3)

```
g++     -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/sens.cpp simulator/src/sensors.cpp -lm -o $WORK/E/sens_gcc
clang++ -std=c++20 -O2 (same) -o $WORK/E/sens_clang;   clang++ -stdlib=libc++ (same) -o $WORK/E/sens_libcxx
for b in gcc clang libcxx; do ./sens_$b first; done > sens_first.out
sh run_repro.sh /work/AI-glider > repro.out                     # original sources, seven builds
sh run_repro.sh /work/AI-glider $WORK/E/fixed > repro_fixed.out  # with the remedy
git -C /work/AI-glider show 10f782d --stat                      # the repository's own record
```
`sens.cpp` links the repository's unmodified `sensors.cpp` against empty estimator functions.
TEXT
out sens_first.out
out repro.out
out repro_fixed.out
cat <<'TEXT'
### 6.8 Seed sweeps of autopilot_test (E3, E4)

```
sh make_seeds.sh /work/AI-glider
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/seeds.cpp <the four libraries> -lm -o $WORK/E/seeds
./seeds holds 1 5 > seeds_holds_1_5.tsv; sh run_seeds.sh
python3 summarise.py seeds_holds_*.tsv; python3 summarise.py seeds_rescues_*.tsv        # seeds_summary_holds_rescues.out
python3 summarise.py seeds_broken_*.tsv; ... seeds_radio_*.tsv; ... seeds_two_1_100.tsv  # seeds_summary_other.out
awk -F'\t' '$8==0' seeds_broken_*.tsv                                                    # the two failing checks
```
Failing checks: `broken_50cm_fault2` (fault 2 is `Fault::Airspeed`), seed 25: 1.355818, seed 46: 1.393063, limit 1.35.
Over the 100 seeds: mean 1.213, standard deviation 0.059, six values above 1.30.
TEXT
out seeds_summary_other.out
out seeds_summary_holds_rescues.out
cat <<'TEXT'
### 6.9 Statistics of gusts and sensor noise (Sound; not worth modelling)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/gust.cpp <the four libraries> -lm -o $WORK/E/gust && ./gust > gust.out
./sens_gcc stats > sens_stats.out
```
TEXT
out gust.out
out sens_stats.out
cat <<'TEXT'
### 6.10 Step size inside the closed loop; inputs held over a step; GNSS latency (Sound; not worth modelling)

```
X_SUBSTEPS=4 ./seeds_x holds 1 5 > x_substeps4.tsv        # compared with x_baseline.tsv in substeps.out
gcc -std=c17 -O2 -Isim/include $WORK/E/zoh.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/zoh && ./zoh > zoh.out
for g in 20 60 200 300; do X_GNSS=$g ./seeds_x holds 1 5 > x_gnss_$g.tsv; done   # x_gnss.out
```
TEXT
out substeps.out
out zoh.out
out x_gnss.out
cat <<'TEXT'
### 6.11 Cockpit (E5, E6, E7)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/camera.cpp simulator/src/scene.cpp <the four libraries> -lm -o $WORK/E/camera && ./camera > camera.out
gcc -std=c17 -O2 -Isim/include $WORK/E/mix.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/mix && ./mix > mix.out
python3 loop_emulation.py > loop_emulation.out
```
`camera` runs the repository's `CameraRig::update` and `view_projection`. `mix` is the flight model alone.
`loop_emulation.py` copies two rules of `main.cpp` and `flight.cpp` by hand and is not a run of the program.
Read, not run: `main.cpp` (`run`, the panel), `transmitter.cpp`, `renderer.cpp` (two buffers, flip-discard,
`Present(1, 0)`), the shaders.
TEXT
out camera.out
out mix.out
out loop_emulation.out
} > report.md
wc -l report.md
