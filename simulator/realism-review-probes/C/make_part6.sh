#!/bin/sh
# Assembles part 6 of the report (probes, commands, the output the findings rely on) from the files in out/.
# usage: sh make_part6.sh > part6.md      (reads only; runs the small analysis scripts, no simulation)
cd /work/realism-review/C
run() { echo; echo '```'; echo "\$ $*"; "$@" 2>&1; echo '```'; }
cut200() { cut -c1-"${1:-260}"; }

cat <<'TXT'
## 6. Probes

Everything is in `/work/realism-review/C/`. Nothing in `/work/AI-glider` or in
`/work/realism-review/build` was written (`git -C /work/AI-glider status --porcelain`
printed nothing at the end of the work). Every program ran single-threaded; no single run took more than 3 minutes.

### 6.0 How the probes are built

Two build lines. `sh build_unpatched.sh $PWD/x.cpp $PWD/x` is the command of shared.md: the probe against the
prebuilt, untouched libraries (the repository's own wind and ground). `sh patched/build.sh $PWD/x.cpp $PWD/x`
compiles my copies `patched/flight_patched.cpp` (copy of `simulator/src/flight.cpp`) and
`patched/aircraft_patched.c` (copy of `sim/src/aircraft.c`) and names their objects before the libraries, so the
linker takes my `Flight` and my `aircraft_step` and never pulls the library's.

What the patched copies add, all switched off by default (`struct Patch` in `patched/flight.h`):

| option | meaning |
|---|---|
| `wind_model` 0 | the repository's gusts, same code path, same random numbers |
| 1 | MIL-F-8785C low-altitude Dryden gusts u, v, w (scales and intensities follow height and airspeed), uniform over the aircraft |
| 2 | 1 + the tail meets the gust later by tail arm / airspeed (history buffer) |
| 3 | 2 + roll gust p_g, MIL-F-8785C form: sigma_p = sigma_w sqrt(0.8 (pi L_w / 4b)^(1/3) pi^2 / (8 b L_w)), time constant 4b / (pi V) (from memory, unverified against the standard) |
| 4 | 2 + roll gust in the form JSBSim uses (Yeager 1998): sigma_p = 1.9 sigma_w / sqrt(L_w b), time constant sqrt(L_w b) / (2.6 V) |
| `roll_gust_on_original` | repository gusts + the MIL roll gust |
| `wind_from_deg`, `shift_*`, `lull_*`, `tail_to_wind_until` | direction the wind comes from; a turn or a drop of the mean wind at a given time |
| `convective_sigma_w`, `convective_length` | an added first-order vertical gust of given size and length (frozen: time constant = length / airspeed) |
| `steady_updraught`, `thermal_w`, `thermal_radius` | uniform rising air; a thermal w0 exp(-r^2/R^2) that drifts with the wind |
| `launch_*` | throw speed (through the air or over the ground), pitch, bank, yaw, rates |
| `Touchdown` extended | which point touched first, airspeed, ground speed, bank, pitch, drift, wind along the track |
| `sim_patch_ground_effect` (aircraft) | wing induced angle and downwash at the tail scaled by (16h/b)^2 / (1 + (16h/b)^2) |

Validity of the harness: with the default `Patch` the patched build prints the same 745 lines as the unpatched
`autopilot_test -v`, byte for byte.
TXT
run md5sum baseline_autopilot_test.txt patched_model0_autopilot_test.txt out/patched_model0_recheck.txt
run sh -c "grep -c FAIL baseline_autopilot_test.txt; tail -1 baseline_autopilot_test.txt; tail -1 baseline_flight_test.txt; grep -n 'distance\|mean sink' baseline_flight_test.txt"

cat <<'TXT'

### 6.1 Gust statistics of the repository (finding C6, lead L1)

`wind_stats.cpp` (unpatched library) writes the gust every 10 ms; `analyse_gust.py` gives the standard deviation,
the 1/e time and the integral time, and compares the spectrum with a first-order 2 s process.
Commands: `./wind_stats hand 2 1200 1 > out/gust_hand_w2.csv`, `./wind_stats hand 4 1200 1 > out/gust_hand_w4.csv`,
`./wind_stats fly 4 600 1 0 > out/gust_fly50_w4.csv`, `./wind_stats fly 4 600 1 1 > out/gust_flyES_w4.csv`,
then `python3 analyse_gust.py file W` for each (collected in `out/analyse_gust.txt`).
TXT
run cat out/analyse_gust.txt

cat <<'TXT'

### 6.2 Reference numbers: MIL-F-8785C low-altitude model, smooth-terrain spectra (findings C3, C6)

`reference_table.py` evaluates the MIL low-altitude formulas (constants as in the opened
`sources/jsbsim/FGWinds.cpp`) and integrates the smooth-terrain spectra as coded in the opened
`sources/turbsim/VelocitySpectra.f90` (`Spec_SMOOTH`, neutral and unstable).
TXT
run cat out/reference_table.txt

cat <<'TXT'

### 6.3 The Dryden implementation does what it says

`dryden_check.cpp` + `analyse_dryden.py`: `./dryden_check 3 4 600 1 0 30 > out/dryden_50_w4_h30.csv`,
`./dryden_check 3 4 600 1 1 30 > out/dryden_ES_w4_h30.csv`.
TXT
run python3 analyse_dryden.py out/dryden_50_w4_h30.csv 0.5
run python3 analyse_dryden.py out/dryden_ES_w4_h30.csv 1.37

cat <<'TXT'

### 6.4 The whole autopilot_test under other gust models (finding C6, C7)

`patched/ap_test_patched.cpp` is `simulator/tests/autopilot_test.cpp` with `f.patch = g_patch;` after each of the
eight `Flight f(...)`. `./patched/ap_test_patched -v model=1 > out/ap_model1.txt` and so on for 2, 3, 4;
`./patched/ap_test_patched -v rollgust=1 > out/ap_model0_rollgust.txt`. Number of FAIL lines and last line of each:
TXT
run sh -c 'for f in out/ap_model1.txt out/ap_model2.txt out/ap_model3.txt out/ap_model4.txt out/ap_model0_rollgust.txt; do echo "$f: $(grep -c FAIL $f) FAIL lines; last line: $(tail -1 $f)"; done'

cat <<'TXT'

### 6.5 The `holds` scenario with 20 seeds under each model (findings C6, C7)

`holds_stats.cpp` repeats `holds()` of `autopilot_test.cpp` (throw, climb to 30 m, autopilot, 15 s to settle, 60 s
level, circle) and writes the excursions instead of judging them. Commands: `./holds_stats model=0 seeds=20 >
out/holds_m0.csv`, the same with `model=1..4` and `model=0 rollgust=1` (`holds_m0roll.csv`);
`python3 compare_holds.py repo=out/holds_m0.csv Dryden=out/holds_m1.csv +tail=out/holds_m2.csv
+rollMIL=out/holds_m3.csv +rollYeager=out/holds_m4.csv repo+roll=out/holds_m0roll.csv > out/compare_holds.txt`.
Columns: standard deviations are means over the seeds; lowest, highest, largest are the worst over the seeds.
TXT
run cat out/compare_holds.txt
echo
echo 'Runs outside the level band under the MIL roll gust are banked take-overs (target bank not zero):'
run python3 -c "
import csv
for r in csv.DictReader(open('out/holds_m3_v2.csv')):
    if int(r['level_bad'])>0 or abs(float(r['l_bank_target']))>0.01:
        print(r['airframe'],'wind',r['wind'],'seed',r['seed'],'level_bad',r['level_bad'],'target bank',r['l_bank_target'],'bank low/high',r['l_bank_low'],r['l_bank_high'],'bank minus target low/high',r['l_dbank_low'],r['l_dbank_high'])
"

cat <<'TXT'

### 6.6 Roll and pitch gust sizes (finding C7, lead L2)

`python3 roll_gust_check.py > out/roll_gust_check.txt`: the MIL roll-gust size against a strip-theory integral of
the inertial-subrange structure function over the span.
TXT
run cat out/roll_gust_check.txt

cat <<'TXT'

### 6.7 Rising air (finding C3)

Uniform rising air, calm, seed 1: `./holds_stats model=0 wind=0 seeds=1 updraught=X > out/holds_updraught_X.csv`.
TXT
run python3 -c "
import csv
print('updraught  airframe  | level 60 s: highest above target, m | lowest/highest speed, share of cruise | throttle lowest..highest | circle: highest above target, m')
for u in ('0','0.5','0.8','1.0','1.2','1.5','2.0'):
    for r in csv.DictReader(open(f'out/holds_updraught_{u}.csv')):
        print(f\"  {u:>4s}     {r['airframe']:8s} |  {float(r['l_h_high']):7.2f}  |  {float(r['l_v_low']):.2f} / {float(r['l_v_high']):.2f}  |  {float(r['l_thr_low']):.2f}..{float(r['l_thr_high']):.2f}  |  {float(r['c_h_high']):7.2f}\")
"
echo
echo 'Convective vertical gust added (sigma 0.55 m/s, length 32 m), W10 = 2 m/s, 20 seeds:'
echo '`./holds_stats model=0 convective=0.55 clength=32 wind=2 seeds=20 > out/holds_m0_conv055_w2.csv`, the same with `model=3`.'
run sh -c "python3 compare_holds.py repo=out/holds_m0.csv MIL=out/holds_m3.csv repo+conv=out/holds_m0_conv055_w2.csv MIL+conv=out/holds_m3_conv055_w2.csv | grep -A6 'wind 2 m/s' | cut -c1-250"
echo
echo 'The two descents without a pilot inside a thermal (core w0, radius 40 m, centred on the glider when the radio is lost, drifting with the wind), W10 = 2 m/s, 3 seeds, 600 s limit:'
echo '`./descent radio model=0 thermal=W0 radius=40 wind=2 seeds=3`, `./descent fallback ...`'
for s in radio fallback; do for w in 1.0 1.5 2.0; do run python3 show.py out/descent_${s}_thermal$w.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink; done; done

cat <<'TXT'

### 6.8 The throw (findings C2, C8, lead L5)

`launch_env.cpp` (patched build, default = the repository's throw). `./launch_env speed > out/launch_speed.csv`,
likewise `pitch`, `roll`, `wind`, `downwind`, `tiny`, `trimspeed`. mode 0 = hands off, motor off (the scenario of
`flight_test`); mode 1 = hands off with 60 % motor; mode 2 = the test's pilot with 60 % motor.
TXT
for s in speed pitch roll tiny; do run sh -c "python3 show.py out/launch_$s.csv sweep,wind,seed,over_ground,pitch_rate,height_3s_or_20s,time | cut -c1-200"; done
run python3 -c "
import csv, collections
for name in ('wind','trimspeed','downwind'):
    g=collections.OrderedDict()
    for r in csv.DictReader(open(f'out/launch_{name}.csv')):
        g.setdefault((r['airframe'],r['wind'],r['mode'],r['speed'],r['over_ground']),[]).append(r)
    print(f'out/launch_{name}.csv   airframe wind mode speed over_ground | throws landed crashed flying | release airspeed min..max | touch sink median | worst bank max')
    for k,v in g.items():
        n=len(v); s=sorted(float(r['touch_sink']) for r in v); a=[float(r['release_airspeed']) for r in v]
        print('  ',*k,'|',n,sum(r['end'].lower()=='landed' for r in v),sum(r['end'].lower()=='crashed' for r in v),sum(r['end'].lower()=='flying' for r in v),'|',f'{min(a):.1f}..{max(a):.1f}','|',f'{s[n//2]:.2f}','|',f\"{max(float(r['worst_bank']) for r in v):.1f}\")
"
echo
echo 'Decision D8 with the unpatched library: `./hands_off_wind 50 1 > out/hands_off_wind.csv` (1 s in the hand, as flight_test), `./hands_off_wind 50 20 > out/hands_off_wind_wait20.csv`, `./hands_off_wind 30 1.5`; `python3 summarise_hands_off.py file`.'
run cat out/hands_off_wind_summary.txt
run cat out/hands_off_wind_wait20_summary.txt
run python3 summarise_hands_off.py out/hands_off_wind_wait1p5_30seeds.csv
echo
echo 'The same throw under three atmospheres (patched build): `./hands_off_models 50 1 > out/hands_off_models.csv`.'
run python3 -c "
import csv, collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('out/hands_off_models.csv')): g[(r['atmosphere'],r['airframe'],float(r['wind']))].append(r)
print('atmosphere airframe wind | throws landed | touch sink median max | |bank| at touch median max | pitch at touch median min | distance min max')
for k,v in sorted(g.items()):
    n=len(v); s=sorted(float(r['sink']) for r in v); b=sorted(abs(float(r['roll'])) for r in v); p=sorted(float(r['pitch']) for r in v); d=sorted(float(r['distance']) for r in v)
    print(f'{k[0]:7s} {k[1]:8s} {k[2]:3.0f}  |  {n:3d}  {sum(r[\"end\"]==\"landed\" for r in v):3d}  |  {s[n//2]:5.2f} {s[-1]:5.2f}  |  {b[n//2]:5.1f} {b[-1]:5.1f}  |  {p[n//2]:6.1f} {p[0]:6.1f}  |  {d[0]:5.1f} {d[-1]:5.1f}')
"

cat <<'TXT'

### 6.9 The descents without a pilot (findings C1, C4, leads L6)

Unpatched library, the scenario of `flight_test`: `./fallback_wind 20 > out/fallback_wind.csv`.
TXT
run python3 -c "
import csv, collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('out/fallback_wind.csv')): g[(r['airframe'],float(r['wind']))].append(r)
print('airframe  wind  runs  landed  crashed  | start height | touch sink: median  max | fastest airspeed: median max | worst bank: median max')
for k,v in sorted(g.items()):
    n=len(v); s=sorted(float(r['touch_sink']) for r in v); f=sorted(float(r['fastest_airspeed']) for r in v); b=sorted(float(r['worst_bank']) for r in v)
    print(f'{k[0]:8s}  {k[1]:3.0f}   {n:3d}    {sum(r[\"end\"]==\"landed\" for r in v):3d}     {sum(r[\"end\"]==\"crashed\" for r in v):3d}    |  {sum(float(r[\"start_height\"]) for r in v)/n:5.1f} m   |   {s[n//2]:5.2f}  {s[-1]:5.2f}    |   {f[n//2]:5.1f}  {f[-1]:5.1f}   |  {b[n//2]:5.1f}  {b[-1]:5.1f}')
"
echo
echo 'Patched build (records the touchdown): `./descent fallback model=0 seeds=20 > out/descent_fallback_m0.csv`, `model=3`, `./descent radio model=0 seeds=20`, `model=3`; `./descent fallback model=0 wind=0 seeds=1 height=15|60|100`; `python3 summarise_descent.py files`.'
run sh -c "python3 summarise_descent.py out/descent_fallback_m0.csv out/descent_fallback_m3.csv out/descent_radio_m0.csv out/descent_radio_m3.csv out/descent_fallback_h15_calm.csv out/descent_fallback_h60_calm.csv out/descent_fallback_h100_calm.csv | cut -c1-300"

cat <<'TXT'

### 6.10 Wind from another side; the glider carried tail to wind (finding C5)

`./holds_stats model=0 from=90 wind=4 seeds=10 > out/holds_m0_from90_w4.csv`, likewise 180 and 270;
`./tailwind FROM W 20 > out/tailwind_FROM_wW.csv`; `./tailwind 0 W 20 5 NOSE > out/turn_wW_tail5_noseNOSE.csv`
(5 s tail to wind, NOSE s nose to wind, then thrown into the wind).
TXT
run sh -c "python3 compare_holds.py north=out/holds_m0.csv east=out/holds_m0_from90_w4.csv south=out/holds_m0_from180_w4.csv west=out/holds_m0_from270_w4.csv | grep -A6 'wind 4 m/s' | cut -c1-250"
run cat out/tailwind_summary.txt
run python3 show.py out/tailwind_180_w4.csv from,wind
run python3 -c "
import csv
print('thrown INTO the wind after 5 s held tail to wind:  W10  nose-to-wind time  airframe | runs | tube written off in the hand | within 3 s of the throw | by 30 m | runs below 0.7 of cruise | lowest true airspeed share | largest bank')
for w,n in (('4','0.1'),('6','0.1'),('6','3')):
    rows=list(csv.DictReader(open(f'out/turn_w{w}_tail5_nose{n}.csv')))
    for af in ('50cm','EasyStar'):
        v=[r for r in rows if r['airframe']==af]
        print(f\"   W10 {w}  nose {n:>3s} s  {af:8s} | {len(v)} | {sum(int(r['tube_failed_in_hand']) for r in v):2d} | {sum(int(r['tube_failed_3s']) for r in v):2d} | {sum(int(r['tube_failed_at_30m']) for r in v):2d} | {sum(float(r['lowest_true_airspeed_share'])<0.7 for r in v):2d} | {min(float(r['lowest_true_airspeed_share']) for r in v):.2f} | {max(float(r['largest_bank']) for r in v):.1f}\")
"

cat <<'TXT'

### 6.11 Smaller checks (part 4)

Mean wind halved, or turned by 90 degrees, within 5 s from 60 s after the throw, W10 = 4 m/s, 10 seeds:
`./holds_stats model=0 wind=4 seeds=10 lull=0.5 lulltime=60 lullseconds=5`, `... shift=90 shifttime=60 shiftseconds=5`.
TXT
run sh -c "python3 compare_holds.py repo=out/holds_m0.csv repo+lull=out/holds_m0_lull_w4.csv repo+shift=out/holds_m0_shift_w4.csv MIL=out/holds_m3.csv MIL+lull=out/holds_m3_lull_w4.csv | grep -A7 'wind 4 m/s' | cut -c1-250"
echo
echo 'Ground effect, flight model alone: `gcc -std=c17 -O2 -I/work/AI-glider/sim/include -Ipatched ground_effect.c patched/aircraft_patched.c -lm -o ground_effect && ./ground_effect`'
run cat out/ground_effect.csv
