#!/usr/bin/env python3
"""Assembles report.md = report_parts_1_5.md + part 6 (probes: command, purpose, output kept)."""
import os, re, subprocess
D = os.path.dirname(os.path.abspath(__file__)) + "/"
def out(name, first=None, grep=None, cut=None):
    lines = open(D + name).read().rstrip("\n").split("\n")
    if grep: lines = [l for l in lines if re.search(grep, l)]
    note = ""
    if first and len(lines) > first:
        note = f"\n[first {first} of {len(lines)} lines; the rest is in {name}]"
        lines = lines[:first]
    if cut: lines = [l[:cut] for l in lines]
    return "```\n" + "\n".join(lines) + note + "\n```\n"

BUILD = "gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I."
P = []
def add(title, purpose, commands, *blocks):
    P.append(f"### {title}\n\n{purpose}\n\n```\n{commands.strip()}\n```\n\n" + "\n".join(blocks))

add("6.0 Set-up and identity",
    "All commands are run in `/work/realism-review/A/`. `R` is `/work/AI-glider` (read only), `B` is `/work/realism-review/build` (read only). `aircraft_copy.c` is a byte-identical copy of `sim/src/aircraft.c`; `access.h` includes it textually so that probes reach the static functions; `trimlib.h` holds the trim solver and finite-difference derivatives. `aircraft_var.c` is the patched copy: every change is behind a switch read from a `KN_*` environment variable, and with none set it reproduces the library. `./build.sh <probe.c> [-DVARIANT]` is the compile line below. Single thread throughout; the longest single run was the stock `autopilot_test` (27 to 78 s of CPU depending on load).",
    f"""cmp aircraft_copy.c /work/AI-glider/sim/src/aircraft.c     # identical; sha256 62de7f050f8f9aeb...
{BUILD} p00_identity.c -lm -o p00_identity                         # textual copy
gcc -std=c17 -O2 -I$R/sim/include p00_lib.c $B/sim/libglider_sim.a -lm -o p00_lib   # prebuilt library
./p00_identity > a; ./p00_lib > b; cmp a b                         # identical output (20 s of flight with moving controls and wind, both airframes)
{BUILD} -DVARIANT p00_identity.c -lm -o p00_identity_var; ./p00_identity_var        # largest relative difference to the library 7.5e-15
$B/sim/aircraft_test; $B/simulator/flight_test; $B/simulator/autopilot_test          # stock, unmodified: 0 failures each
(cd $R && git status --short | wc -l; git rev-parse --short HEAD)                   # 0 ; b1a6712""",
    "Stock `aircraft_test` values used as the baseline (from `variant_base.out`, which is the patched copy with no switch set and prints the same numbers):\n", out("variant_base.out", first=27))

add("6.1 p01_polar: lift, drag and moment of sections and whole aircraft, −20 to +60°",
    "Deliverable (a). Section coefficients straight from `coefficients()` at the flight Reynolds number of each panel; whole-aircraft CL, CD, Cm about the centre of gravity from `derivative()` at fixed speed, elevator 0 and ±25°, tail off. Full tables: `polar_section_*.csv`, `polar_aircraft_*.csv`.",
    f"{BUILD} p01_polar.c -lm -o p01_polar && ./p01_polar > p01_polar.out",
    out("p01_polar.out"))

add("6.2 p02_trim: trimmed glide, derivatives, trim against elevator, level flight, climb",
    "Static trim solve (cross-checked against a 120 s simulation), stability and control derivatives by central differences, glide speed against fixed elevator, throttle for level flight, hands-off climb against throttle. Note: beyond about +2° (50 cm) and +2.5° (EasyStar) of up elevator, and beyond about −4.5°, the continuation lands on post-stall or negative-lift equilibria; those rows are real equilibria of the model but not the attached glide.",
    f"{BUILD} p02_trim.c -lm -o p02_trim && ./p02_trim > p02_trim.out",
    out("p02_trim.out"))

add("6.3 p03_fullthrottle: hands-off full-throttle time history",
    "Shows that the EasyStar's steady hands-off climb diverges in roll after the 40 s at which `aircraft_test` samples it, at two step sizes; and the same with lattice-level downwash, where the divergence comes before 40 s.",
    f"""{BUILD} p03_fullthrottle.c -lm -o p03_fullthrottle && ./p03_fullthrottle > p03_fullthrottle.out
{BUILD} -DVARIANT p03_fullthrottle.c -lm -o p03_fullthrottle_var
KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007 ./p03_fullthrottle_var | head -22 > p03_fullthrottle_downwash.out""",
    out("p03_fullthrottle.out"), out("p03_fullthrottle_downwash.out"))

add("6.4 p04_wingonly and vlm.py: the strip wing against a vortex lattice",
    "`p04_wingonly` zeroes tail areas and body drag and prints wing-alone derivatives of the code (also to `wingonly.csv`, which `vlm.py` reads). `vlm.py`: horseshoe lattice, 4 chordwise × 48 spanwise, same planform and dihedral break, flat wake along the free stream, forces by Kutta-Joukowski on bound segments and on the chordwise legs (the legs carry the sideslip loading of a flat wing; without them the dihedral effect comes out half as large). Validation block first. One downwash row (50 cm, tail 0.15 c above the wing plane) is invalid: the sample points sit on wake lines.",
    f"""{BUILD} p04_wingonly.c -lm -o p04_wingonly && ./p04_wingonly > p04_wingonly.out
python3 vlm.py > vlm.out            # 4 s
python3 gmatrix.py > gmatrix.out    # writes gmatrix.h: 12x12 strip influence matrices from the same lattice""",
    out("p04_wingonly.out"), out("vlm.out"), out("gmatrix.out"))

add("6.5 p05_controls and p06_rollstep: control power against deflection",
    "`p05`: static rolling moment against aileron at three speeds (EasyStar), pitching moment against elevator, yawing moment against rudder at 0 and 10° of sideslip. `p06`: simulated aileron step from trimmed level flight, bank after 0.25, 0.5 and 1 s. The `_var` runs repeat them with the lift limit moved by 60% of the flap's lift increment (`KN_FLAP_CLMAX=0.6`), with a 12° stall blend (`KN_STALL_WIDTH_DEG=12`), and both. In `p05_controls_var.out` only the static moments are used: the steady-roll-rate column there lands on a second root and is not relied on.",
    f"""{BUILD} p05_controls.c -lm -o p05_controls && ./p05_controls > p05_controls.out
{BUILD} p06_rollstep.c -lm -o p06_rollstep && ./p06_rollstep > p06_rollstep.out
{BUILD} -DVARIANT p06_rollstep.c -lm -o p06_rollstep_var
(KN_FLAP_CLMAX=0.6 ./p06_rollstep_var; KN_FLAP_CLMAX=0.6 KN_STALL_WIDTH_DEG=12 ./p06_rollstep_var; KN_STALL_WIDTH_DEG=12 ./p06_rollstep_var) > p06_rollstep_var.out
{BUILD} -DVARIANT p05_controls.c -lm -o p05_controls_var && KN_FLAP_CLMAX=0.6 ./p05_controls_var > p05_controls_var.out""",
    out("p05_controls.out"), out("p06_rollstep.out"), "With the three remedies, in the order of the command above:\n", out("p06_rollstep_var.out"))

add("6.6 p07_prop, p15_prop65, p16_climb_vs_thrust: thrust, power and the throttle law",
    "Deliverable (b). Thrust and electrical power against airspeed and throttle; what the configured static thrust implies for rotation speed and efficiency; level-flight throttle and climb under the coded law and under T0·x·(x − V/V0) (`KN_THRUST_LAW=1`, droop `KN_THRUST_DR`). `p15`: power for a 65 mm disc and the static thrust a given electrical power can give. `p16`: climb against static thrust.",
    f"""{BUILD} -DVARIANT p07_prop.c -lm -o p07_prop && ./p07_prop > p07_prop.out
{BUILD} p15_prop65.c -lm -o p15_prop65 && ./p15_prop65 > p15_prop65.out
{BUILD} p16_climb_vs_thrust.c -lm -o p16_climb_vs_thrust && ./p16_climb_vs_thrust > p16_climb_vs_thrust.out""",
    out("p07_prop.out"), out("p15_prop65.out"), out("p16_climb_vs_thrust.out"))

add("6.7 p08_static: static numbers under each variant",
    "One line per airframe: trim, slowest glide, static margin, elevator power, lateral derivatives, level throttle, full-throttle climb, bank and speed 60 s and 180 s after 1° and 5° of rudder. `P08_RETRIM=1` retrims with elevator to the baseline speed. Lines are long (up to 425 characters).",
    f"""{BUILD} -DVARIANT p08_static.c -lm -o p08_static
env <switches of the block heading> ./p08_static     # one run per block below, baseline first; collected in p08_variants.out""",
    out("p08_variants.out"))

add("6.8 p09_power_effects: reaction torque and thrust line",
    "`KN_TORQUE_PER_THRUST` (m, rolling moment per newton of thrust) on the 50 cm; `KN_THRUST_Z` (m, thrust line above the centre of gravity) on the EasyStar and the 50 cm. The probe sets the switches itself.",
    f"{BUILD} -DVARIANT p09_power_effects.c -lm -o p09_power_effects && ./p09_power_effects > p09_power_effects.out",
    out("p09_power_effects.out"))

add("6.9 p10_neuralfoil: computed section data for comparison",
    "NeuralFoil 0.4.3 with aerosandbox 4.3.3 from PyPI in `ext/venv` (a neural surrogate of XFoil: computed, not measured; its own confidence figure is printed; the flat plate rows have low confidence and are not used).",
    "ext/venv/bin/python p10_neuralfoil.py > p10_neuralfoil.out",
    out("p10_neuralfoil.out"))

add("6.10 Stock tests of the repository against model variants",
    "`build_stock_tests.sh` compiles `aircraft_var.c` and links the unmodified `sim/tests/aircraft_test.c`, `simulator/tests/flight_test.cpp` and `simulator/tests/autopilot_test.cpp` against it and the prebuilt libraries in `$B`. `run_variant.sh <label> KN_...` runs the three and keeps `variant_<label>.out` (all of the first two, failures of the third) and `variant_<label>.out.full` (verbose autopilot log). `summarize.py` condenses verbose logs into the range of each check over the runs.\n\nThe variants: `thrustlaw` A5; `lattice` A1 (`KN_USE_G`: strip lift from the influence matrix; `KN_CLB_PLANAR`: the flat-wing sideslip rolling moment the strips cannot hold; `KN_CLMAX_SCALE=1.15`: section limit raised so that the whole-wing maximum stays where it was; `KN_TAIL_INC_*`: tail incidence reset in degrees for the same glide speed); `flap`, `stallwide`, `flapstall`, `cmstall` A3 and A9; `thrustz05`, `thrustz10` A7; `torque` A8; `downwash` A4; `battlow` A2; `tailq` tail dynamic pressure 0.8; `propdrag` A10; `kextra` +0.02 on the wing's CL² drag factor.",
    """./build_stock_tests.sh
./run_variant.sh base
./run_variant.sh thrustlaw KN_THRUST_LAW=1 KN_THRUST_DR=0.2
./run_batch1.sh          # the other thirteen, one after the other; switches in the table below
python3 summarize.py variant_base.out.full variant_<label>.out.full""",
    "Switches and failure lines of every variant (`grep -E 'switches|FAIL|failure'`, at most 14 lines each):\n",
    "".join(f"`variant_{l}.out`\n" + out(f"variant_{l}.out", grep=r"switches|FAIL|failure", first=14)
            for l in "base thrustlaw lattice flap stallwide flapstall cmstall thrustz05 thrustz10 torque downwash battlow tailq propdrag kextra".split()),
    "Fixed-rudder and elevator checks across the variants (50 cm 1° rudder bank, EasyStar 1° rudder bank | 50 cm 5° rudder speed, m/s | 50 cm 2° down elevator speed, m/s | hands-off throw distance, m: 50 cm | EasyStar):\n",
    "```\n" + subprocess.run(r"""cd %s && for f in variant_*.out; do printf "%%-22s" ${f#variant_}; grep "1 deg rudder: bank" $f | sed 's/.*deg  *\([0-9.-]*\)  *\[.*/\1/' | tr '\n' ' '; grep "5 deg rudder" $f | sed 's/.*m\/s  *\([0-9.-]*\)  *\[.*/ | \1/' | tr '\n' ' '; grep "2 deg down" $f | sed 's/.*m\/s  *\([0-9.-]*\)  *\[.*/ | \1/' | tr '\n' ' '; grep "distance, m" $f | awk '{printf " | throw %%s", $4}'; echo; done""" % D, shell=True, capture_output=True, text=True).stdout + "```\n",
    "Autopilot checks, baseline against the lattice-coupled wing and against end-of-charge thrust (range over the runs, F = failures/runs; rows with a failure, and the EasyStar bank rows):\n",
    "```\n" + subprocess.run(f"cd {D} && python3 summarize.py variant_base.out.full variant_lattice.out.full variant_battlow.out.full | grep -E 'F[1-9]|^airframe|EasyStar .*bank|height lost' | cut -c1-170", shell=True, capture_output=True, text=True).stdout + "```\n",
    "Rescue and fault checks, baseline against thrust law, 12° blend, downwash, torque:\n",
    "```\n" + subprocess.run(f"cd {D} && python3 summarize.py variant_base.out.full variant_thrustlaw.out.full variant_stallwide.out.full variant_downwash.out.full variant_torque.out.full | grep -E '^airframe|height lost|largest bank after|height range' | cut -c1-200", shell=True, capture_output=True, text=True).stdout + "```\n")

add("6.11 p11_bankloop: what breaks the 50 cm bank loop, and at which gain",
    "A reduced copy of `holds()` from the stock autopilot test (climb by hand to 30 m, autopilot on, 15 s, 60 s level, 20° circle, 8 s, 60 s), seed 1, wind 0, 2 and 4 m/s, printing bank ranges. Linked against `aircraft_var.c` and the prebuilt simulator, supervisor and flight software. `KN_CLP_SCALE` scales only the roll-rate part of each wing strip's angle. `p11_bankloop_gain` is the same probe linked with `control_gain.c`, a copy of `flight/src/control.c` whose only changes are that the 50 cm `rudder_per_roll` and `MAX_AILERON` can be set from the environment (`diff <(sed 1d control_gain.c) $R/flight/src/control.c` shows them); with nothing set it reproduces the baseline line for line.",
    """gcc -std=c17 -O2 -Wno-unused-function -I$R/sim/include -I. -c aircraft_var.c -o aircraft_var_new.o
g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include p11_bankloop.cpp \\
    $B/simulator/libglider_flight.a aircraft_var_new.o $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm -o p11_bankloop
./p11_bankloop both                                   # model as it stands
KN_CLP_SCALE=0.9|0.8|0.7|0.6|0.52 ./p11_bankloop      # -> p11_clp.out
L="KN_USE_G=1 KN_CLB_PLANAR=1 KN_CLMAX_SCALE=1.15 KN_TAIL_INC_50=-1.216 KN_TAIL_INC_ES=-0.787"
env $L ./p11_bankloop both; env $L KN_CLP_SCALE=1.86 ./p11_bankloop     # -> p11_lattice.out
gcc -std=c17 -O2 -I$R/flight/include -I$R/sim/include -I$R/supervisor/include -c control_gain.c -o control_gain.o
g++ ... p11_bankloop.cpp $B/simulator/libglider_flight.a aircraft_var_new.o control_gain.o $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm -o p11_bankloop_gain
env $L P_RUDDER_PER_ROLL_50=0.25|0.20|0.15|0.125|0.10 ./p11_bankloop_gain ; P_RUDDER_PER_ROLL_50=0.30|0.40|0.50 ./p11_bankloop_gain   # -> p11_gain.out
g++ ... $R/simulator/tests/autopilot_test.cpp ... aircraft_var_new.o control_gain.o ... -o var_autopilot_test_gain
./var_autopilot_test_gain -v > gain_base_default.full; P_MAX_AILERON=1.0 ./var_autopilot_test_gain -v > gain_base_ail10.full
KN_FLAP_CLMAX=0.6 P_MAX_AILERON=1.0 ./var_autopilot_test_gain -v > gain_flap_ail10.full     # 0 failures in all three; summarize.py shows identical ranges""",
    "Model as it stands:\n",
    "```\n" + subprocess.run(f"cd {D} && ./p11_bankloop both", shell=True, capture_output=True, text=True).stdout + "```\n",
    out("p11_clp.out"), out("p11_lattice.out"), out("p11_gain.out"))

add("6.12 p12_stall: held up elevator and flare",
    "Up elevator held from the trimmed glide: ranges between 10 and 40 s. Flare: elevator stepped up at 1.0 m height, state when the centre of gravity reaches the ground. Three blocks: model as it stands; 12° stall blend; 12° blend with shifted lift limit and a stall pitching moment. `p12_stall_lattice.out`: lattice-coupled wing with the coded 3° blend. `var_polar/`: whole-aircraft lift curves of these variants (`p01_polar` built with `-DVARIANT`).",
    f"""{BUILD} -DVARIANT p12_stall.c -lm -o p12_stall
(./p12_stall; KN_STALL_WIDTH_DEG=12 ./p12_stall; KN_STALL_WIDTH_DEG=12 KN_FLAP_CLMAX=0.6 KN_CM_STALL=0.15 ./p12_stall) > p12_stall.out
env $L ./p12_stall | grep -E "held|flare  \\+4|flare  \\+6|flare \\+10" > p12_stall_lattice.out""",
    out("p12_stall.out"), out("p12_stall_lattice.out"),
    "Whole-aircraft lift (and pitching moment) against body angle of attack at trim speed: code | lattice-coupled wing | code with 12° blend, and the drop within 4° after the first peak:\n",
    "```\n" + subprocess.run("""cd %s && python3 - <<'PY'
import csv
d='%s'
def load(p):
    r=list(csv.DictReader(open(p))); return {float(x['alpha_body_deg']):x for x in r}
for name in ('50cm','easystar'):
    b=load(d+f'polar_aircraft_{name}.csv'); l=load(d+f'var_polar/lattice_{name}.csv'); w=load(d+f'var_polar/wide_{name}.csv')
    print(name)
    for a in (0,2,4,5,6,7,8,9,10,11,12,13,14,16,18,20,25,30):
        print(f"  {a:5.1f}  {float(b[a]['CL']):6.3f} ({float(b[a]['Cm']):+.3f}) | {float(l[a]['CL']):6.3f} ({float(l[a]['Cm']):+.3f}) | {float(w[a]['CL']):6.3f} ({float(w[a]['Cm']):+.3f})")
    for lab,t in (('code',b),('lattice',l),('12 deg blend',w)):
        pk=max((float(t[a]['CL']),a) for a in t if 0<=a<=16)
        after=min(float(t[a]['CL']) for a in t if pk[1]<=a<=pk[1]+4)
        print(f"   {lab}: first peak {pk[0]:.3f} at {pk[1]:.1f} deg; lowest within 4 deg after it {after:.3f} ({100*(after/pk[0]-1):+.0f}%%)")
PY""" % (D, D), shell=True, capture_output=True, text=True).stdout + "```\n")

add("6.13 p13_sensitivity: how far the guessed parameters move the headline numbers",
    "Model as it stands; only the configuration changes, over the ranges `sizing/sizing.py` itself gives or a plain percentage.",
    f"{BUILD} p13_sensitivity.c -lm -o p13_sensitivity && ./p13_sensitivity > p13_sensitivity.out",
    out("p13_sensitivity.out"))

add("6.14 p14_modes: modes of the linearised model",
    "Eight-state linearisation about the trimmed glide by central differences on `derivative()`, eigenvalues with numpy. Blocks: as it stands; roll-rate angle × 0.52; lattice-coupled wing; downwash lag.",
    f"""{BUILD} -DVARIANT p14_modes.c -lm -o p14_modes
./p14_modes | python3 p14_modes.py; KN_CLP_SCALE=0.52 ./p14_modes | python3 p14_modes.py; env $L ./p14_modes | python3 p14_modes.py; KN_DOWNWASH_LAG=1 ./p14_modes | python3 p14_modes.py""",
    out("p14_modes.out"))

add("6.15 p17_estimates: hand estimates",
    "Textbook forms written from memory, with the configuration's numbers; assumed dimensions are marked ASSUMED in the output.",
    "python3 p17_estimates.py > p17_estimates.out",
    out("p17_estimates.out"))

add("6.16 p18_trim_elev and p19_tail_size: trim against elevator, and the tail-size criterion",
    "`p18`: glide speed against fixed down elevator for the model, for downwash × 0.72 and for the lattice-coupled wing (tail incidence reset each time for the same neutral speed). `p19`: for each tail area the incidence is reset for a 5.905 m/s neutral glide; then static margin and speed with 2° and 3° of down elevator (trim solve and 30 s simulation).",
    f"""{BUILD} -DVARIANT p18_trim_elev.c -lm -o p18_trim_elev
(./p18_trim_elev; KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007 ./p18_trim_elev; env $L ./p18_trim_elev) > p18_trim_elev.out
{BUILD} -DVARIANT p19_tail_size.c -lm -o p19_tail_size
(./p19_tail_size; KN_DOWNWASH_SCALE=0.72 ./p19_tail_size) > p19_tail_size.out""",
    out("p18_trim_elev.out"), out("p19_tail_size.out"))

add("6.17 Other things read or run",
    "`python3 /work/AI-glider/sizing/sizing.py` (read only): the sizing table; for \"our own 50 cm\" optimistic glide ratio 9.3, sink 0.67 m/s, 2.71 W; pessimistic 7.0, 0.89 m/s, 4.06 W; battery-to-thrust efficiency 0.30 to 0.45 times 0.87. Files read: `sim/src/aircraft.c`, `sim/include/sim/aircraft.h`, `sim/include/sim/math3d.h`, `sim/tests/aircraft_test.c`, `simulator/src/flight.cpp`, `simulator/src/flight.h`, `simulator/tests/*.cpp`, `simulator/README.md`, `flight/src/control.c`, `Design/small-glider.md`, `Design/glider-design.md` (first 120 lines), `sizing/sizing.py`. Sources tried and not reached: m-selig.ae.illinois.edu (403), GitHub code search (502).",
    "python3 /work/AI-glider/sizing/sizing.py")

parts = open(D + "report_parts_1_5.md").read().rstrip("\n")
open(D + "report.md", "w").write(parts + "\n\n## 6. Probes\n\n" + "\n".join(P) + "\n")
print("report.md written:", sum(1 for _ in open(D + "report.md")), "lines")
