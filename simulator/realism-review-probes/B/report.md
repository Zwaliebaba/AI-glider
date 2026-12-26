# Specialist B: flight dynamics

Repository `/work/AI-glider` at commit `b1a6712` (code identical to `ee79937`). Nothing in the repository was changed. All probes are in `/work/realism-review/B/`. No published source could be opened in this session, so every literature number below is marked "from memory, unverified"; none of the findings' numbers depends on one. Units are SI; angles in degrees where stated.

Conventions used below: "50 cm" is `aircraft_50cm_config()`, "EasyStar" is `aircraft_easystar_config()`. "Glide" is the steady state with neutral controls and the motor off (5.905 m/s and 8.161 m/s). "Level cruise" is level flight at the controller's cruise speed (6.4 and 8.4 m/s). Material means: over 10% on a speed, sink or power; over 25% on a mode time constant or control power; or a changed test verdict or decision.

## 1. Verdict

1. **Pilot practice.** Unstalled flight is believable in kind: trim speeds, turn radius, a quick and well-damped pitch response, a 4 to 7 s phugoid and a strongly self-levelling 50 cm glider. It should not be trusted at and beyond the stall, where a wing drops four to seven times faster than a softer and more likely lift curve gives and held up-elevator ends in a 10 to 17 m/s spiral (B1), nor for stick gearing (the stall sits at 8 to 10% of back stick, B6), nor for power-on handling (no propeller torque, no thrust-line pitch change, B5).
2. **Software verification.** The verdicts of `autopilot_test` did not move under any change of the dynamics I tried (lateral wing loads times 0.63, inertia from 0.7 to 2.1 times, downwash lag, softer stall, 0.5° of wing twist, propeller torque): 0 failures on the airframe concerned, rescue height 2.3 to 3.1 m throughout; a 1° fin offset gave one marginal failure. The tests never reach the stall on purpose and never fly an asymmetric airframe, which is where the model is weakest.
3. **Design numbers.** D1 (1° of rudder after radio loss) is the weak one: it holds only for an exactly symmetric airframe. Half a degree of wing twist or 1° of fin offset moves the steady bank by 14 to 38°, more than the 1° of rudder does (B2), and strip theory makes the roll damping and dihedral effect about 1.5 times too large (B3). D8 (soft landing from a hands-off throw) flips with 1 m/s more throw speed or 7° more pitch (B4). D2, D3, D7, D10 (wings held level) and D11 are not contradicted by the dynamics.

Modes (numerical linearisation, 8 states, central differences; `p02_modes.py`):

| Mode | 50 cm, glide 5.90 m/s | 50 cm, level 6.4 m/s (elevator −0.76°, throttle 0.312) | EasyStar, glide 8.16 m/s | EasyStar, level 8.4 m/s (elevator −0.23°, throttle 0.156) |
| --- | --- | --- | --- | --- |
| Short period | −25.1 ± 9.2j: ωn 26.75 rad/s, ζ 0.939 | ωn 28.95 rad/s, ζ 0.943 | −8.76 ± 5.89j: ωn 10.55 rad/s, ζ 0.830 | ωn 10.87 rad/s, ζ 0.831 |
| Phugoid | T 4.22 s, ζ 0.150 | T 4.69 s, ζ 0.206 | T 6.49 s, ζ 0.105 | T 6.75 s, ζ 0.128 |
| Roll | −47.8/s: τ 20.9 ms | τ 19.3 ms | −32.9/s: τ 30.4 ms | τ 29.5 ms |
| Dutch roll | T 0.613 s, ζ 0.261 (ωn 10.62 rad/s) | T 0.572 s, ζ 0.262 | T 1.328 s, ζ 0.225 (ωn 4.86 rad/s) | T 1.291 s, ζ 0.230 |
| Spiral | −0.437/s: stable, τ 2.29 s | stable, τ 4.09 s | −0.050/s: stable, τ 19.9 s | +0.046/s: unstable, doubles in 15.0 s |

Full-throttle climb, neutral elevator: 50 cm (5.57 m/s, pitch 27.3°, climb 2.27 m/s) spiral +0.401/s, doubles in 1.73 s; EasyStar (6.99 m/s, pitch 42.7°, climb 4.58 m/s) +0.756/s, doubles in 0.92 s. With the lateral wing loads corrected by lifting line (B3) the roll time constants become 32.5 and 43.9 ms, the 50 cm spiral −0.319/s (τ 3.14 s) and the EasyStar's glide spiral +0.004/s (neutral). Longitudinal and lateral blocks are decoupled to 1.4·10⁻⁸. Eigenvectors are printed by `p02_modes.py` (`out_p02_modes.txt`).

Trim (`p04_trim_tables.py`, `p20_misc.py`):

| | 50 cm | EasyStar |
| --- | --- | --- |
| Glide, neutral controls | 5.905 m/s, sink 0.855 m/s, body α 3.26° | 8.161 m/s, sink 0.829 m/s, L/D 9.79 |
| Stall (wing at C_Lmax in steady glide) | 5.07 m/s at elevator +2.0° | 6.59 m/s at elevator +2.55° |
| Best glide | L/D 6.88 at 5.54 m/s (elevator +0.75°) | L/D 10.05 at 7.23 m/s (elevator +1.25°) |
| Minimum sink | 0.739 m/s, at the stall | 0.662 m/s, at the stall |
| Nose-down elevator | −2° gives 7.53 m/s, −3° 9.22 m/s, −4° 13.4 m/s; beyond −4.5° a 20 m/s dive | −2.5° gives 13.2 m/s; −3.5° a 25 m/s dive |
| Level at glide speed | throttle 0.282 | throttle 0.151 |
| Level at cruise | 6.4 m/s: elevator −0.76°, throttle 0.312, 3.14 W | 8.4 m/s: elevator −0.23°, throttle 0.156, 13.8 W |
| Full throttle, neutral elevator | 5.57 m/s, path 24.1°, climb 2.27 m/s, 8.73 W | 6.99 m/s, path 40.9°, climb 4.58 m/s, 124.9 W |

## 2. Findings

```
ID:         B1
Title:      Lift collapses within 3° past the stall, so a stalled wing rolls off at +109/s (50 cm) and
            +77/s (EasyStar), and held up-elevator ends in a fast spiral
Class:      wrong magnitude (two guessed constants)
Where:      sim/src/aircraft.c, coefficients(), lines 143-157: the 3° blend and clamp(1.1 sin 2α, ±0.8)
Now:        C_L = (1 − s)·clamp(a(α − α0), ±C_Lmax) + s·clamp(1.1 sin 2α, ±0.8),
            s = clamp((|a(α − α0)| − C_Lmax)/(a·3°), 0, 1).
            Section C_L falls from 0.95 to 0.43 in 3° (50 cm) and from 1.00 to 0.41 (EasyStar):
            dC_L/dα = −11.3 and −12.7 per rad, −2.6 times the attached slope.
Reality:    Roll damping of a strip is proportional to its local dC_L/dα, so the growth rate of a wing
            drop is about (ρ·V·S·b²/(4·I_xx))·(−dC_L/dα)/6 and scales with the post-stall slope.
            Thin and plate-like sections at Reynolds numbers of 30 000 to 150 000 stall gently: C_L stays
            within roughly 10 to 20% of C_Lmax for 5 to 10° past the stall, a slope of 0 to about −2 per
            rad (Pelletier and Mueller, "Low Reynolds number aerodynamics of low-aspect-ratio, thin/flat/
            cambered-plate wings", 2000; Selig et al., "Summary of Low-Speed Airfoil Data", 1995 on:
            both from memory, unverified).
Effect:     - Usable back stick: in a steady glide the wing reaches C_Lmax at +2.0° of elevator (50 cm,
              5.07 m/s) and +2.55° (EasyStar, 6.59 m/s), out of 25° (p04, p20).
            - Steady states with +3° to +16° of elevator are stalled with a lateral root of +108.6/s
              (50 cm, doubling in 6 ms) and +72 to +77/s (EasyStar); the EasyStar also has a longitudinal
              root of +5 to +6.5/s there (p04, p14).
            - Elevator ramp of 5°/s with 0.5° of initial bank: 30° of bank 0.31 s after C_Lmax, peak roll
              rate 155°/s (50 cm); 0.43 s and 92°/s (EasyStar) (p15).
            - Held elevator of 12°, 16°, 20° (50 cm) settles in a spiral at 14.2, 12.75, 11.3 m/s with
              12.6, 11.95, 10.6 m/s of sink; EasyStar at 16°, 20°, 25°: sink 16.7, 15.1, 12.95 m/s (p05).
            - The EasyStar released after an upset does not settle: airspeed 5.4 to 15.3 m/s, bank up to
              53°, mean sink 1.94 m/s, 40 to 60 s after release (p24).
            - With a 12° blend and a floor of 0.9·C_Lmax (slope −0.5 per rad): roll root +5.7/s and
              +3.8/s; 30° of bank 1.34 s and 2.96 s after C_Lmax; held 12° gives 2.4 m/s of sink instead
              of 12.6 (50 cm); the EasyStar's longitudinal instability is gone and after the same upset
              it settles to 7.8 to 8.5 m/s (p14, p15, p24).
            - Test verdicts with the softer curve: aircraft_test 0 failures, flight_test 0 failures,
              autopilot_test 0 failures, rescue height 2.41 to 2.58 m as with the stock curve. No test
              reaches the stall on purpose; those that touch it by accident are B4 and B8.
Evidence:   probe: p04_trim_tables.py, p05_stall_straight.py, p14_stall_softness.py, p15_symmetry.py,
            p24_release_cycle.py, run_variant_tests.sh "B_BLEND_DEG=12 B_POST_FLOOR=0.9" auto
Touches:    pilot practice (D12, D13): slow flight, the flare and stall recovery are learnt on a wing that
            snaps. Software verification: D4, the aileron limit of 0.4 is justified in control.c by this
            tip stall (in level cruise the down-going tip passes C_Lmax at 12.8° of aileron, 0.51 of
            travel: margin 4.47° of α from p19, divided by 0.35); D11, the floor of 0.6 of cruise is
            3.84 m/s, below the model's 5.07 m/s stall speed. D7 is not changed.
Change:     In Section (aircraft.h) add stall_blend (rad) and post_stall_floor (share of max_lift) and use
            them in coefficients(): s over stall_blend instead of 3°, and |plate lift| not below
            post_stall_floor·max_lift for |α| < 45°. Defaults 12° and 0.9 until measured. Source of the
            values: guessed now; published plate data at these Reynolds numbers would do (not opened in
            this session); the stage-3 logs settle it (a wings-level stall gives the break of C_L against
            α from accelerometer and airspeed, the roll-off rate gives the slope).
Test:       aircraft_test: elevator ramp of 5°/s with 0.5° of bank, "from C_Lmax to 30° of bank takes at
            least 1 s", and "12° of elevator held: sink below 4 m/s".
Effort:     S
Confidence: high that the model does this (trim analysis and three time-domain probes agree); medium that
            the real aircraft are this much gentler (sources not opened, the softer constants are a guess)
```

```
ID:         B2
Title:      The radio-loss fallback (D1) is decided on an exactly symmetric airframe; half a degree of
            wing twist steers more than the 1° of rudder
Class:      missing effect
Where:      sim/src/aircraft.c, aircraft_init() (mirror-image panels, no asymmetry or trim parameter);
            simulator/src/flight.cpp line 36 (fallback_us[rudder] = 1520); supervisor/src/supervisor.c
            line 56 (default 1511, "Set this per aircraft on the bench") and line 202 (fixed pulses)
Now:        Left and right panels are mirror images and the fin is on the centreline, so bank is zero at
            zero rudder. In fallback every servo goes to a fixed pulse: rudder 1° (0.55° with the
            supervisor's default), elevator 1500 µs. Result: bank 9.72° (50 cm), 15.73° (EasyStar); sink
            0.894 and 0.971 m/s; radius 21.7 and 28.8 m. Every rudder angle has a stable helical steady
            state; sink passes 2 m/s at 3.4° (50 cm) and 3.9° (EasyStar).
Reality:    A built foam aircraft has a few tenths of a degree of twist between its wings and a fin that
            is off by about a degree (guessed tolerances; no source). The pilot trims this out in flight,
            but the fallback pulses are absolute, so the trim is lost at the moment of radio loss: the
            aircraft flies with its raw asymmetry plus 1° of rudder, and with the elevator at its
            mechanical centre instead of its trimmed position.
Effect:     Steady bank from p10 (Newton continuation, confirmed by 180 s flights):
            - 50 cm, 0.5° of differential wing incidence: ±14.0° at zero rudder; with the 1° of fallback
              rudder +29.1° (sink 1.26 m/s, radius 9.6 m) or −3.2° (radius 66 m, it flies away). Fin 1°
              off: ∓18.7° at zero rudder; with fallback −7.9° or +33.4° (sink 1.43 m/s).
            - The rudder angle at which sink passes 2 m/s moves from 3.4° to 1.6° (twist) and 1.5° (fin).
            - EasyStar, 0.5° of twist: 38.1° at zero rudder, 46.5° with fallback, sink 2.77 m/s.
              Fin 1° off: ∓23.4° at zero rudder; −13.7° or +31.3° with fallback.
            - Repository tests on the variants: flight_test, EasyStar fallback "mean sink 2.298 [0.5, 2]
              FAIL" and "survives FAIL" (twist +0.5°), "survives FAIL" (twist −0.5°, fin −1°); the 50 cm
              fallback still passes; "hands-off throw lands softly" FAILS for the 50 cm in all four
              variants. autopilot_test: 0 failures with 0.5° of twist; 1 failure with the fin 1° off
              (50 cm, wind 2, seed 3, "circle: least bank −10.072 [−10, 5]").
            - Elevator: 2° of lost elevator trim spans the range from the stall (5.07 m/s at +2.0°) to
              7.53 m/s (−2°) on the 50 cm glider (p04).
Evidence:   probe: p10_sensitivity.py, run_variant_tests.sh with B_WARP_DEG=±0.5 and B_FIN_DEG=±1
            (out_tests_variants_fast.txt, out_tests_variants_autopilot.txt)
Touches:    design numbers: D1, also D8 and D14; software verification (no test flies an out-of-trim
            airframe)
Change:     AircraftConfig gets wing_twist (rad, added as ±twist/2 to the panel incidences of the two
            halves) and fin_offset (rad, added to the fin incidence), default 0. flight_test flies the
            fallback over twist ±0.5° and fin ±1° and reports the worst sink. Values: twist is measurable
            on the bench with an incidence gauge; the sum of all asymmetries is the rudder and aileron
            trim the pilot ends up with in stage 3. For the aircraft itself, D1 should read "trimmed
            neutral plus 1°": the fallback pulses have to come from the trimmed stick positions, not from
            1500 µs plus a constant.
Test:       flight_test: fallback on each airframe with the four asymmetries, once with absolute pulses
            and once relative to trim; the band on mean sink must hold in every case.
Effort:     M
Confidence: high for the model numbers; medium for the size of real asymmetries (guessed)
```

```
ID:         B3
Title:      Strip theory makes every antisymmetric wing load too large: roll damping, dihedral effect and
            aileron power by 1/0.63 (50 cm) and 1/0.69 (EasyStar)
Class:      wrong magnitude
Where:      sim/src/aircraft.c, derivative(), wing panel loop (lines 186-222): each panel's lift from its
            own local α with the whole-wing slope a = 2π/(1 + 2/AR)
Now:        C_lp = −a/6 = −0.727 (50 cm), −0.805 (EasyStar); dihedral effect C_lβ(wing) = −0.248, −0.148;
            C_lδa = 0.317 (EasyStar).
Reality:    The slope a is right for a uniform change of α; an antisymmetric load induces more downwash
            per unit of load and unloads the tips. Prandtl lifting line for the same rectangular
            planforms with a 2π section slope gives C_lp = −0.457 and −0.548, C_lβ = −0.159 and −0.105,
            aileron power times 0.62 and 0.68 (p09; the lift slope from the same code is 4.195 and 4.647
            against the model's 4.363 and 4.833, so the symmetric case is fine). Closed-form check: an
            elliptic wing has C_lp = −(π/4)·AR/(AR + 4) = −0.418 at AR 4.545.
Effect:     With the antisymmetric part of the wing circulation scaled by 0.63 (50 cm) and 0.69 (EasyStar)
            (p18, p10):
            - roll time constant 20.9 → 32.5 ms and 30.4 → 43.9 ms (+55%, +44%);
            - spiral root, 50 cm glide: −0.437 → −0.319/s (τ 2.29 → 3.14 s, +37%); at 6.4 m/s level
              −0.244 → −0.146/s. EasyStar glide: −0.050 → +0.004/s (neutral); level cruise: +0.046 →
              +0.096/s (doubling in 15 → 7.2 s);
            - fallback, 1° of rudder: bank 9.7° → 13.0° (50 cm), 15.7° → 22.1° (EasyStar, sink 1.13 m/s);
              sink passes 2 m/s at 3.1° and 3.5° instead of 3.4° and 3.9°;
            - steady roll rate per degree of aileron is unchanged (4.7°/s per degree; 30° of bank on 5°
              of aileron after 1.95 s against 1.92 s, p22), because power and damping shrink together;
            - repository tests: aircraft_test 2 failures (EasyStar "bank 60 s after a 45 deg upset" 8.8
              against [0, 3], "1 deg rudder: bank" 22.0 against [3, 20]); flight_test 0 failures (EasyStar
              fallback mean sink 1.22 m/s); autopilot_test 0 failures also when combined with apparent
              roll inertia and downwash lag (rescue height 2.41 to 2.61 m).
Evidence:   derivation and probe: p09_lifting_line.py, p18_anti_check.py, p10_sensitivity.py, p17 (spiral
            root unchanged when L_β, L_p, L_r scale together, which is why the correction must act on
            circulation and not on C_L), run_variant_tests.sh "B_ANTI=0.63", "B_ANTI=0.69"
Touches:    design numbers: D1 (bank in fallback +33% and +41%; the EasyStar is spirally neutral, not
            stable); software verification: D4, roll loop (plant roll time constant +50%), verdicts hold
Change:     Small: in derivative(), split the wing panels' speed·C_L into the mean of each mirror pair and
            the difference, and multiply the difference by κ = 0.63 or 0.69 before forming the forces (15
            lines; what the probe does). κ is computed from the planform by lifting line (p09), not
            measured. Better, at M: a 12×12 influence matrix from horseshoe vortices, solved each call,
            which also gives the induced drag and the downwash at the tail from the same circulation.
            Flight check in stage 3: the spiral time constant and the steady bank per degree of rudder.
Test:       aircraft_test: roll time constant from a roll-rate release within 15% of 33 ms (50 cm) and
            44 ms (EasyStar); re-centre the two EasyStar bands above.
Effort:     S for the factor, M for the influence matrix
Confidence: high for the ratio (lifting line and the closed form agree, and the symmetric slope checks);
            medium for the low Reynolds number wing, where section slopes are not exactly 2π
```

```
ID:         B4
Title:      "A hands-off throw lands softly" (D8) holds at the one throw tested; 1 m/s more speed, 7° more
            pitch or 5° of bank ends as "crashed"
Class:      validation gap
Where:      simulator/tests/flight_test.cpp, hands_off_throw_lands; simulator/src/flight.cpp, launch()
            (7.5 m/s, 3° nose up, 1.8 m) and the landing rule at line 177 (sink below 2 m/s)
Now:        One throw per airframe, calm air. 50 cm: touches down at 18.14 m with 1.62 m/s of sink and
            −12.1° of pitch; EasyStar: 17.79 m, 1.62 m/s.
Reality:    A hand throw scatters by at least ±1 m/s and ±5° in pitch and bank (judgement). Whether the
            aircraft meets the ground on the falling or the rising half of its phugoid (T 4.2 and 6.5 s,
            flight time 3 s) decides the sink at touchdown.
Effect:     p16 (model alone; it reproduces flight_test's distances to 0.01 m):
            - 50 cm: the nominal throw passes C_Lmax by 0.28° of α at the top (lowest speed 4.53 m/s
              against a 5.07 m/s stall). 8.5 m/s: sink 2.37 m/s, crashed. Pitch 10°: 2.34, crashed. 5° of
              initial bank: 2.55, crashed, while 10° of bank lands (1.58). 6.5 and 9.5 m/s, pitch 20° and
              −5° land.
            - EasyStar: pitch 10°: 2.58, crashed; pitch 20°: 4.52, crashed; 6.0 m/s: 3.47, crashed;
              9.5 m/s lands at 31.2 m, outside the 8 to 30 m band.
            The non-monotonic pattern (5° of bank crashes, 10° lands) comes from the stall cliff of B1 and
            the round-off of B8.
Evidence:   probe: p16_throw.py (out_p16_throw.txt)
Touches:    design numbers: D8; pilot practice: D13 (what a pilot concludes about an acceptable throw)
Change:     No change to the model. flight_test flies a grid (speed 6.5 to 9.5 m/s, pitch −5 to 20°, bank
            0 to 10°, wind 0 and 2 m/s) and reports the share that lands softly; D8 is restated as the
            envelope that works. Parameters: the scatter of a real throw can be read from the first
            seconds of the stage-3 logs.
Test:       the grid itself, with a required share (for example 12 of 14 for the 50 cm glider)
Effort:     S
Confidence: high
```

```
ID:         B5
Title:      Power-on flight is too benign: no propeller torque, no thrust-line pitch change, and the
            hands-off full-throttle climb is an unstable equilibrium kept by exact symmetry
Class:      missing effect
Where:      sim/src/aircraft.c, thrust() and derivative() (thrust along x through the centre of gravity,
            no moment); sim/tests/aircraft_test.c lines 86-88 and 150 (40 s hands-off climb)
Now:        M_thrust = 0. Full throttle with neutral elevator: 2.27 m/s of climb at 5.57 m/s (50 cm),
            4.58 m/s at 6.99 m/s (EasyStar).
Reality:    Reaction torque Q = k·D·T with k = C_P/(2π·C_T) of about 0.08 to 0.18 for small propellers
            (from memory, unverified), so Q/T is 0.005 to 0.012 m for a 65 mm propeller and about 0.016 m
            for the EasyStar's. A pusher on a pod above the wing pitches the nose down with power:
            M = −z·T, with z of some centimetres (not measured; the EasyStar's 0.08 to 0.10 m is from
            memory, unverified). Both are bench measurements: a torque arm on a scale, and a ruler.
Effect:     - Spiral root in the full-throttle climb: +0.401/s (50 cm, doubling in 1.73 s), +0.756/s
              (EasyStar, 0.92 s) (p02). With 1° of initial bank the 50 cm passes 30° of bank at 12.0 s
              and climbs 1.30 m/s at 40 s; the EasyStar passes 60° at 7.2 s and climbs 0.52 m/s at 40 s
              at 16.4 m/s (p20).
            - Torque of Q/T = 0.003 m, a quarter of the estimate: aircraft_test "full-throttle climb rate"
              reads 1.07 m/s against [2, 4] (50 cm) and 0.48 against [2.5, 6] (EasyStar): FAIL. With
              0.0116 m: 0.54 and 0.23 m/s. To climb straight the 50 cm needs 3.1° of rudder with 2.2° of
              sideslip, the EasyStar 1.4° of aileron (p21).
            - flight_test and autopilot_test with torque 0.0116 and 0.0163 m: 0 failures (a pilot or the
              controller holds the wings level; worst bank in the piloted climb 2.6 to 7.7°).
            - Thrust line, EasyStar: z = 6 cm moves the elevator for level flight at 8.4 m/s from −0.23°
              to +0.90°, and full throttle with neutral elevator from 6.99 m/s climbing 4.58 m/s to
              12.4 m/s climbing 3.92 m/s (z = 9 cm: 13.5 m/s, 3.22 m/s) (p21). autopilot_test: 0 failures
              at z = 3 cm; at 6 cm the EasyStar passes and two 50 cm lines fail (a 6 cm offset is not
              claimed for the 50 cm glider).
Evidence:   probe: p02_modes.py, p20_misc.py, p21_power_effects.py, run_variant_tests.sh "B_TORQUE=..."
            auto, "B_THRUST_Z=0.06" auto (out_tests_variants_power_inertia.txt)
Touches:    pilot practice: D13 (the launch at full throttle), D12; design numbers: D10 (the climb rates
            are wings-held-level numbers); software verification: D4 (elevator trim against throttle)
Change:     AircraftConfig gets thrust_line_height z (m) and torque_per_thrust k_Q (m); in derivative()
            add moment.y −= z·T and moment.x −= k_Q·T (sign by propeller rotation). Both from the bench.
Test:       aircraft_test: fly the climb with the wing leveller of flight_test's pilot() and band the
            climb rate and the rudder or aileron it needs; keep the hands-off climb only as a check that
            the bank diverges.
Effort:     S
Confidence: high that the climb is spirally unstable in the model (eigenvalue and time history agree);
            low for the sizes of Q/T and z (unmeasured)
```

```
ID:         B6
Title:      Stick gearing: all three surfaces travel 25°, and the elevator's useful range is 8 to 15% of
            the stick
Class:      uncertain parameter
Where:      sim/src/aircraft.c lines 36 and 68 (max_deflection = 25°, one value for all surfaces);
            simulator/src/flight.cpp line 26 (500 µs = the limit); simulator/src/transmitter.cpp lines
            90-91 (a key = 0.35 of the stick)
Now:        δ = stick·25.6°, clipped at 25°; effectiveness 0.55 (elevator, rudder) and 0.35 (aileron).
Reality:    The throw is set by the linkage of each aircraft; 10 to 15° is usual for the elevator of a
            small foam model (judgement; the EasyStar manual's throws are from memory, unverified). It is
            a five-minute bench measurement per surface.
Effect:     - Elevator between "trim speed doubles" and "wing at C_Lmax": −3.75° to +2.0° (50 cm), −3.0°
              to +2.55° (EasyStar), 12 to 15% of forward and 8 to 10% of back stick (p20). One key is
              9.0° of elevator, 4.5 times what stalls the 50 cm glider.
            - Pitch: 7.4°/s and 0.078 g per degree of elevator (50 cm, peak 0.06 s after the step),
              5.2°/s and 0.076 g per degree (EasyStar, peak 0.27 s) (p06).
            - Rudder, 50 cm: 1° gives 3.3° of bank after 1 s and 8.5° after 5 s; 5° gives 30° after
              2.46 s; one key (9°) 30° after 1.06 s and 2 m/s of sink after 1.38 s; full rudder 30° after
              0.34 s, 60° after 0.44 s, over 10 m/s after 1.34 s, 19.5 m/s and 58.5 m lost after 5 s,
              ending near 20.2 m/s at 400°/s of roll. The README's "spiral dive within seconds" holds.
            - Aileron, EasyStar: 4.68°/s per degree; 5° gives 30° after 1.95 s, 10° (the controller's
              limit of 0.4) 0.98 s, 25° 0.36 s; 1.1° of adverse sideslip per degree of aileron.
            If the real throws are half of 25°, every stick-to-response number halves, and so do the
            controller's gains and limits, which are written in shares of travel.
Evidence:   probe: p06_control_response.py, p20_misc.py, p04_trim_tables.py
Touches:    pilot practice: D12, D13; software verification: D4
Change:     Three limits in AircraftConfig (elevator, rudder, aileron) in place of max_deflection, set
            from the bench; the README states degrees per unit of stick.
Test:       flight_test: full back stick from the glide reaches C_Lmax within a stated time band; the
            configuration's throws equal the measured table.
Effort:     S
Confidence: high for the model numbers; low for the real throws (not measured)
```

```
ID:         B7
Title:      Mass properties are estimates: pitch inertia of the 50 cm glider is probably 1.5 to 2.1 times
            the model's, and 2.8 mm of balance shift moves the trim speed by 8%
Class:      uncertain parameter
Where:      sim/src/aircraft.c lines 19 and 26 (inertia, wing_ahead_of_cg), 50 and 57 (EasyStar)
Now:        I = diag(3.8, 3.1, 6.7)·10⁻⁴ kg m², no product of inertia; centre of gravity 6 mm behind the
            wing quarter chord.
Reality:    A build-up from the mass budget in Design/small-glider.md (foam shell with tail 34 g, battery
            22 g, motor set 8 g, electronics, servos, reserve) at assumed positions gives I_xx = 2.2 to
            3.8·10⁻⁴ (wing foam of 10 to 18 g), I_yy = 4.5 to 6.7·10⁻⁴ (the tail and the boom on a 0.25 m
            arm dominate), I_zz = 6.6 to 9.6·10⁻⁴, I_xz about +3·10⁻⁵ (p20; positions are guesses). The
            design document itself says the balance may not work out. A bifilar pendulum and a balance
            point give all of this on the bench to about 5%.
Effect:     - With (3.05, 6.64, 9.56)·10⁻⁴: short period ωn 26.7 → 18.3 rad/s (−31%), ζ 0.94 → 0.81;
              Dutch roll period 0.613 → 0.705 s (+15%); phugoid and spiral within 6% (p23).
            - Verdicts with I_yy times 2.1 and I_zz times 1.43: all 50 cm lines of aircraft_test,
              flight_test and autopilot_test pass. (The same factors on the EasyStar, where they are not
              claimed, make its motor-off transient reach the stall: climb 0.31 m/s and fallback sink
              2.19 m/s, "crashed"; both pass again with the softer stall of B1.)
            - Balance: ±2.5% of chord (±2.8 mm) gives a glide at 5.41 or 6.37 m/s (∓8%) and a margin to
              C_Lmax of 1.6° or 4.4° of α (3.2° now); 5% aft (5.5 mm) puts the neutral-elevator glide at
              the stall. EasyStar: ±5.1 mm gives 7.23 or 9.04 m/s (p20).
            - ±30% on one moment at a time: roll time constant ±30%, Dutch roll period ∓13%, short period
              ωn −12% or two real roots; no verdict changes (p10).
Evidence:   probe: p20_misc.py, p23_inertia_modes.py, p10_sensitivity.py, run_variant_tests.sh
            "B_IYY_SCALE=2.1 B_IZZ_SCALE=1.43" auto
Touches:    software verification: D4 (pitch loop; the short-period frequency moves by more than 25%, no
            verdict changes); design numbers: D3 (the 1.4° of tail incidence is tuned to the assumed
            balance point), D11
Change:     No new physics. Replace the six numbers by measured ones for the aircraft that is bought, and
            add I_xz only if it measures above 15% of I_xx (at 15% the Dutch roll damping moves by 13%).
Test:       aircraft_test: band on the short-period frequency (pitch-rate response to an elevator step)
            and on the trim speed against the measured balance point.
Effort:     S
Confidence: medium (the layout is assumed; the direction for I_yy is robust because 4 g of tail at
            0.25 m alone is 2.5·10⁻⁴)
```

```
ID:         B8
Title:      In the stall, round-off decides which wing drops, so any test that touches the stall is not
            reproducible across step sizes or platforms
Class:      numerical
Where:      sim/src/aircraft.c, derivative(): mirror-image panels summed in a fixed order; tests that
            start exactly symmetric
Now:        Unstalled, the model keeps |bank| below 2.2·10⁻¹⁶ rad for 60 s. In the stall the bank is
            non-zero from the first step and grows at 96.6/s (50 cm) and 22.0/s (EasyStar).
Reality:    A real aircraft drops the wing its asymmetry chooses, the same one every time.
Effect:     Elevator ramp of 5°/s from an exactly symmetric glide: 30° of bank 0.62 s (50 cm) and 2.24 s
            (EasyStar) after C_Lmax. The side changes with ±10⁻¹² rad of initial bank, with a step of 0.5
            or 2 ms instead of 1 ms, and with a ramp of 4.99 instead of 5°/s. gcc −O0 and −O2 gave the
            same side here; nothing guarantees it for another compiler or with fused multiply-add (the
            cockpit is built with MSVC). Affected: the nominal hands-off throw (it passes C_Lmax by 0.28°,
            B4) and every motor-cut or pull-up that reaches C_Lmax (B7's EasyStar case).
Evidence:   probe: p15_symmetry.py (out_p15_symmetry.txt)
Touches:    software verification (reproducibility of verdicts), D8
Change:     Give the default airframes a declared small asymmetry once B2's parameters exist (for example
            0.1° of twist), so that the side is physical; or have the tests that rely on symmetry assert
            a positive margin to C_Lmax throughout.
Test:       the throw and the fallback repeated with ±10⁻⁹ rad of initial bank must give the same verdict
            and the same side.
Effort:     S
Confidence: high
```

```
ID:         B9
Title:      The fallback result does not transfer from the polyhedral 50 cm model to an aileron aircraft
            with little dihedral (D14)
Class:      validation gap
Where:      sim/src/aircraft.c, aircraft_50cm_config (dihedral 4° and 16°, no ailerons, span 0.50 m);
            Design/small-glider.md (Ranger 600 Stunt: 600 mm, ailerons, pusher propeller)
Now:        Spiral root −0.437/s (τ 2.3 s), owed to the 16° outer dihedral; 1° of rudder gives 9.7° of
            bank and the bank is proportional to the rudder up to about 2°.
Reality:    Aileron aircraft carry little dihedral; the Ranger's is not known (measure it: a ruler).
Effect:     The same model with other dihedral (p22, 60 s flights):
            - 4° and 8°: −0.118/s (τ 8.5 s); 1° of rudder gives 15° of bank, sink 0.95 m/s;
            - 3° and 3°: +0.095/s (doubling in 7.3 s); 1° gives 25°, sink 1.16 m/s, 7.0 m/s;
            - 0° and 0°: +0.246/s (doubling in 2.8 s); 1° gives 31°, sink 1.40 m/s, 7.7 m/s.
            Once the spiral is unstable, 0.55° of rudder ends at nearly the same bank as 1° (23°, 28°, 32°
            against 25°, 29°, 31°): the end state is set by the airframe, not by the rudder angle, so
            the tuning of D1 ("1° circles, 5° dives") has no handle. Sink stays below 2 m/s in all these
            symmetric cases; with B2's asymmetries and B3's factor it will not everywhere.
Evidence:   probe: p22_ranger_like.py (out_p22_ranger_like.txt)
Touches:    design numbers: D1, D14; software verification: D4 (rudder-per-roll gains tuned on a
            rudder-only airframe)
Change:     A third AircraftConfig for the Ranger 600 as measured (span, chord, dihedral, aileron), flown
            through the fallback and autopilot tests.
Test:       flight_test: radio_loss_glides_down_in_a_turn on the new configuration.
Effort:     S for the configuration once the aircraft is measured
Confidence: medium (the dihedral of the real aircraft is unknown; the trend is robust)
```

## 3. Sound

- **Integration.** The fastest root is −48/s (roll); with the 1 ms step λ·Δt is 0.05, and even the stalled +109/s root is resolved. Symmetric unstalled flight stays symmetric to 2.2·10⁻¹⁶ rad over 60 s.
- **Trim.** The model card and the README are reproduced: 5.9048 m/s and 0.8554 m/s of sink; EasyStar 8.16 m/s, L/D 9.79; "10% of trim takes the EasyStar from 8 to 13 m/s" (2.56° gives 13.2 m/s); "level at about 15% motor" (0.151).
- **Phugoid.** Period 4.22 and 6.49 s against Lanchester's π√2·V/g = 2.67 and 3.70 s. The difference is physical: T = T_Lanchester·√(manoeuvre margin/static margin) = 4.23 and 6.46 s, because at a relative density of μ ≈ 22 pitch damping supplies 62% and 69% of the short-period stiffness (static margin 15.2% and 11.2% of chord, manoeuvre margin 38.0% and 34.2%). Damping ratio 0.150 and 0.105 against 1/(√2·L/D) = 0.104 and 0.072, for the same reason.
- **Short period.** ζ 0.94 and 0.83, reduced frequency ωn·c/2V = 0.25 and 0.13: heavy damping is what a low relative density gives. Pitch response 7.4 and 5.2°/s per degree of elevator, 12.9 and 13.2° per g.
- **Dutch roll.** T 0.61 and 1.33 s, ζ 0.26 and 0.23; moves by at most 15% under every parameter change tried.
- **Steady turns (D2).** Radius within 2 to 3% of V²/(g·tan φ). The 20° circle with the motor off: radius 12.1 m, sink 1.04 m/s (50 cm); 20.9 m, 0.95 m/s (EasyStar); the inner tip keeps 4.4° and 4.1° of α to C_Lmax, and still 4.25° and 3.9° at 45° of bank with the controller's speed schedule (p19).
- **Spiral dive claims (D12).** Full rudder: 30° of bank after 0.34 s, 19.5 m/s and 58.5 m lost after 5 s. 5° of rudder: steady at 68.8° of bank, 13.9 m/s, 6.0 m/s of sink. Both confirmed; the family of fixed-rudder states is continuous, without a threshold.
- **Rescue (D7).** Height lost 2.3 to 3.1 m and largest bank after 4 s 25 to 35° in every variant flown through `autopilot_test`, against a 15 m allowance.
- **Adverse yaw.** Present with the right sign from the tilt of the panel lift vectors (C_np −0.072, C_nδa −0.012): 1.1° of sideslip per degree of aileron on the EasyStar, 2.9° peak on 5° when rudder is mixed in.
- **Diagonal inertia tensor and no body side force.** Their absence moves the results less than the estimates' spread (next part).

## 4. Not worth modelling yet

- **Apparent mass in heave:** 5.82 g = 7.2% of mass (50 cm), 55.2 g = 7.3% (EasyStar); heave time constant 86 → 93 ms and 104 → 111 ms; short-period roots −25.1 ± 9.2j → −26.5 and −21.4.
- **Apparent inertia in roll:** 1.21·10⁻⁴ kg m² = 32% of I_xx (50 cm), 8.59·10⁻³ = 27% (EasyStar): roll time constant 20.9 → 27.7 ms and 30.4 → 38.4 ms, below the 40 ms servo lag and inside the 2.2 to 3.8·10⁻⁴ spread of I_xx itself; all three test programs: 0 failures with I_xx times 1.32. A pendulum measurement in air includes most of it. On the tail: 13.6% and 3.8% of I_yy; fin: 2.0% and 0.9% of I_zz.
- **Downwash lag** (dε/dα 0.61 and 0.46, lag l_t/V = 42 and 67 ms, C_mα̇ about −6.0 and −4.5): time for 63% of the α response 90 → 105 ms and peak pitch rate −14% (50 cm), −2% and −9% (EasyStar); phugoid unchanged; verdicts unchanged.
- **Lift build-up after a gust or a step:** reduced frequency 0.25 and 0.13 (short period), 0.45 and 0.41 (roll), 0.04 to 0.10 (Dutch roll), 0.014 and 0.012 (phugoid). It would turn the roll mode into a pair at 33.5 rad/s, ζ 0.97 (50 cm) and 23.4 rad/s, ζ 0.90 (EasyStar; indicial coefficients from memory, unverified), the same speed as the servo. The gusts have a 2 s correlation time against a heave time constant of 0.09 to 0.10 s, so quasi-steady lift is adequate for them.
- **Product of inertia:** I_xz = ±0.15·I_xx changes the Dutch roll damping from 0.261 to 0.228 or 0.296 and nothing else by more than 2%; the estimate is +0.08·I_xx.
- **Body side force:** a body worth half the fin's side-force slope, 0.3 tail arms ahead of it, moves the 50 cm spiral root from −0.437 to −0.551/s (τ −21%) and the fallback bank from 9.7° to 9.1°; the body's unstable yawing moment is about 4% (50 cm) and 8% (EasyStar) of the fin's (hand estimate).
- **Fin area ±25%:** spiral −0.467 or −0.418/s, fallback bank 8.8° or 10.3° (50 cm); Dutch roll period +12% or −8%.
- **Wing profile drag times 1.25, mass times 1.1:** fallback bank 9.1° and 10.8°, modes within 8%.

## 5. Leads

1. **Apparent mass absent: confirmed in size, corrected in consequence.** 5.82 g against 81 g and 1.213·10⁻⁴ against 3.8·10⁻⁴ kg m² are right (p11). The roll time constant grows by 32% and 26%, but no mode that the pilot or the controller can see changes and no verdict moves. See part 4.
2. **Quasi-steady aerodynamics: confirmed absent, not material.** Reduced frequencies and effects in p11 and p13; see part 4. The missing damping from the rate of change of α is 14% of the peak pitch rate at most.
3. **Inertia: corrected.** I_xx fits a wing at the heavy end of the budget, I_zz ≈ I_xx + I_yy holds, but I_yy looks low by 1.5 to 2.1 times once the 34 g "foam shell with tail" is spread over a 0.25 m tail arm (p20). The product of inertia is about +3·10⁻⁵ and immaterial. Mode sensitivities in B7 and p10.
4. **Fallback and spiral mode: confirmed, with two corrections.** Spiral root −0.437/s (τ 2.29 s) for the 50 cm glide and −0.050/s (τ 19.9 s) for the EasyStar; ±25% on one derivative at a time moves the 50 cm root to −0.29…−0.57 (L_β), −0.61…−0.32 (N_β), −0.28…−0.60 (N_r), −0.53…−0.35 (L_r), and the EasyStar's between 0 and −0.11 (p17); dihedral times 0.75 makes the EasyStar neutral (p10). Corrections: (a) "5° ends in a spiral dive" is not a threshold; the steady bank grows continuously and sink passes 2 m/s at 3.4° and 3.9° (p03). (b) The missing body side force matters little; what the decision really hangs on is exact symmetry (B2), the strip-theory factor (B3) and the dihedral of the aircraft actually flown (B9).
5. **Exact symmetry: confirmed.** Nothing breaks it in unstalled flight. In the stall, round-off does, at 96.6/s and 22.0/s, and it picks the side (B8, p15).

## 6. Probes

All files are in `/work/realism-review/B/`. Python 3 with numpy. Each probe is single-threaded and runs in under three minutes. Outputs are saved as `out_<probe>.txt`.

### Build

```
R=/work/AI-glider; W=/work/realism-review; cd $W/B
# the repository's aircraft.c, unmodified, with the right-hand side exposed (dyn.c includes it)
gcc -std=c17 -O2 -fPIC -shared -I$R/sim/include dyn.c -lm -o libdyn.so
gcc -std=c17 -O0 -fPIC -shared -I$R/sim/include dyn.c -lm -o libdyn_O0.so
# patched copy with knobs (all defaults reproduce the repository)
python3 make_variant.py          # writes aircraft_var.c
gcc -std=c17 -O2 -fPIC -shared -I$R/sim/include -DMODEL_SRC='"aircraft_var.c"' dyn.c -lm -o libdynvar.so
gcc -std=c17 -O2 -I$R/sim/include -c aircraft_var.c -o aircraft_var.o
# the repository's own tests against the patched model
gcc -std=c17 -O2 -I$R/sim/include $R/sim/tests/aircraft_test.c aircraft_var.o -lm -o var_aircraft_test
g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include \
  $R/simulator/tests/flight_test.cpp $W/build/simulator/libglider_flight.a aircraft_var.o \
  $W/build/supervisor/libsupervisor_logic.a $W/build/flight/libflight_software.a -lm -o var_flight_test
g++ ... $R/simulator/tests/autopilot_test.cpp ... -o var_autopilot_test     # same line, other source
./run_variant_tests.sh "<KNOB=value ...>" [auto]     # failing lines of the three tests; auto adds autopilot_test
```

Files: `dyn.c` (C wrapper: `b_rhs` gives the derivative of the 8 states u, v, w, p, q, r, bank, pitch), `glib.py` (trim by Newton, Jacobian by central differences, mode classification, `Model` and `Variant`), `simrun.py` (time histories with the model's own `aircraft_step`, 1 ms, optional 0.04 s servo lag), `make_variant.py`.

Knobs of the variant (environment variables): `B_BLEND_DEG` (3), `B_POST_FLOOR` (0), `B_ANTI` (1; factor on the antisymmetric part of the wing panels' speed·C_L), `B_IXZ`, `B_TORQUE` (m), `B_THRUST_Z` (m), `B_SIDE_AREA`, `B_SIDE_X`, `B_WARP_DEG`, `B_FIN_DEG`, `B_IXX_SCALE`, `B_IYY_SCALE`, `B_IZZ_SCALE`, `B_DOWNWASH_LAG`. The knobs are global to the library: one variant at a time, and a knob applies to both airframes.

### Checks of the tooling

| Check | Command | Result |
| --- | --- | --- |
| Trim reproduces the model card and a 120 s integration | `python3 p01_trim_baseline.py` | 50 cm 5.9048 m/s, sink 0.8554; EasyStar 8.1613 m/s, sink 0.8292, L/D 9.79 |
| Patched copy equals the original at default knobs | `python3 p08_variant_check.py` | largest difference over 4000 random states 1.1·10⁻¹³ |
| Repository tests on the patched copy, default knobs | `./var_aircraft_test`, `./var_flight_test`, `./var_autopilot_test -v` compared with the stock binaries in `$W/build` | identical output, 0 failures each (`out_stock_*.txt`, `out_var_*_default.txt`) |
| Throw reconstruction | `python3 p16_throw.py` | 18.14 and 17.79 m against flight_test's 18.148 and 17.798 m |

### Probes and the output the findings rely on

| Probe | What it does | Output relied on |
| --- | --- | --- |
| `p02_modes.py` | Linearises at glide, level cruise and full-throttle climb; eigenvalues, eigenvectors, Lanchester comparison | The mode table of part 1; climb spiral roots +0.401 and +0.756/s; coupling 1.4·10⁻⁸; Lanchester 2.674 and 3.696 s; static and manoeuvre margins 15.2/38.0% and 11.2/34.2%; μ 21.9 and 21.6 |
| `p03_rudder_turns.py` | Continuation of the fixed-rudder steady states | 50 cm: 1° → bank 9.72°, 6.06 m/s, sink 0.894, R 21.7 m; 2° → 21.0°, sink 1.05; 3° → 37.0°, 1.59; 4° → 58.2°, 3.57; 5° → 68.8°, 13.9 m/s, 6.04; 25° → 20.2 m/s, 18.1. EasyStar: 1° → 15.73°, 8.90 m/s, 0.971, R 28.8 m; 2° → 24.9°; 5° → 47.2°, 14.3 m/s, 2.87 |
| `p04_trim_tables.py` | Trim against elevator and throttle; stability of each trim | The trim table of part 1; stalled trims from +3° to +16° with lateral root +108/s (50 cm), +72 to +77/s and longitudinal +5 to +6.5/s (EasyStar); deep stall from 17°: sink 2.35 to 2.46 m/s (50 cm), about 2.8 m/s (EasyStar) |
| `p05_stall_straight.py` | Elevator ramp of 5°/s then held, 20 s, with 0 and 0.5° of initial bank | Times to 30° of bank (1.10 s for 5 to 25°, 50 cm; 1.62 to 1.68 s EasyStar) and the end states quoted in B1 |
| `p06_control_response.py` | Steps of rudder, elevator, aileron with 0.04 s servo lag | All numbers of B6; rudder derivatives N 57.2, L −20.2 rad/s² per rad; M_δe 494.8 and 62.8 rad/s² per rad; L_δa 154.7 |
| `p07_departure.py` | Crossed and pro-spin controls, stalls in turns, hands-off release | 50 cm full up and full rudder: body α 14.0°, 10.0 m/s, sink 8.3 m/s, p 184°/s, r 68°/s; recovers hands-off, lowest point 13 to 27 m below release. EasyStar full up, full right rudder, full left aileron: α 18°, β −33°, 13.3 to 13.4 m/s, sink 11.6 to 12.1 m/s; five of eight cases "not recovered in 20 s" |
| `p09_lifting_line.py` | Prandtl lifting line for both planforms | 50 cm: slope 4.195 (model 4.363), C_lp −0.457 (−0.727, ratio 0.628), aileron 0.621, C_lβ −0.159 (−0.248, 0.641). EasyStar: 4.647 (4.833), −0.548 (−0.805, 0.681), 0.676, −0.105 (−0.148, 0.710) |
| `p10_sensitivity.py` | One parameter at a time: modes, bank at 0 and 1° of rudder, rudder at which sink passes 2 m/s | Tables in `out_p10_sensitivity.txt`; the numbers of B2, B3, B7 and part 4 |
| `p11_unsteady.py`, `p13_downwash_lag_check.py` | Apparent mass, reduced frequencies, downwash lag, lift build-up (linear and time domain) | Part 4 and leads 1 and 2 |
| `p12_derivatives.py` | Non-dimensional derivatives | 50 cm: C_Lα + C_D 4.71, C_mα −0.714, C_mq −9.99, C_mδe 1.187, C_Yβ −0.438, C_lβ −0.272, C_nβ 0.0943, C_lp −0.729, C_np −0.052, C_lr 0.204, C_nr −0.135, C_nδr 0.065. EasyStar: 5.23, −0.583, −9.95, 0.993, −0.292, −0.157, 0.0717, −0.810, −0.072, 0.193, −0.078, C_lδa 0.317, C_nδa −0.0117. Spiral approximation −0.496 and −0.057/s against exact −0.437 and −0.050/s |
| `p14_stall_softness.py` | Lift curve, stalled roots and stall time histories against blend width and floor | Table in `out_p14_stall_softness.txt`: roll root +108.6 (3°) → +52.1 (6°) → +24.4 (12°) → +10.6 (24°) → +5.7 (12°, floor 0.9) for the 50 cm; +77.2 → +34.9 → +16.0 → +6.4 → +3.8 for the EasyStar |
| `p15_symmetry.py` | Symmetric stall, growth rate of round-off, side against tiny changes and against −O0 | B8 |
| `p16_throw.py` | Hands-off throws over speed, pitch and bank | B4 (table in `out_p16_throw.txt`) |
| `p17_spiral_sensitivity.py` | Spiral root against ±25% of single derivatives of the system matrix | Lead 4 |
| `p18_anti_check.py` | Derivative ratios and modes with the lifting-line factor | Ratios 50 cm: L_v 0.670, L_p 0.640, L_r 0.877, N_v 1.061, N_p 0.681, N_r 1.012; EasyStar: L_v 0.709, L_p 0.694, L_r 0.874, L_δa 0.691; modes of B3 |
| `p19_turns.py` | Coordinated gliding turns at the controller's speed schedule | 50 cm at 20°: 6.60 m/s, elevator −0.05°, rudder 1.91°, sink 1.04, R 12.06 m, margin 4.39°; 30°: R 8.22 m; 45°: R 5.75 m, margin 4.25°. EasyStar at 20°: R 20.94 m, sink 0.95, margin 4.08°; 45°: R 10.09 m, margin 3.89° |
| `p20_misc.py` | Balance point, hands-off climb with 1° of bank, elevator range, inertia build-up | B5, B6, B7 |
| `p21_power_effects.py` | Thrust-line height and propeller torque as trim changes and time histories | B5 |
| `p22_ranger_like.py` | 50 cm model with other dihedral; EasyStar aileron response with the lifting-line factor | B9; B3 (aileron response unchanged) |
| `p23_inertia_modes.py` | Modes of the 50 cm glider with the build-up inertia | B7 |
| `p24_release_cycle.py` | Full aileron or rudder for 3 s, then hands off for 60 s; stock and softer stall | B1 |

### Repository tests on variants (`run_variant_tests.sh`)

Outputs: `out_tests_variants_fast.txt`, `out_tests_variants_autopilot.txt`, `out_tests_variants_power_inertia.txt`, `out_tests_variants_iyy_softstall.txt`, `out_tests_variant_thrustz003_autopilot.txt`.

| Knobs | aircraft_test | flight_test | autopilot_test |
| --- | --- | --- | --- |
| none | 0 failures | 0 | 0; rescue height 2.41 to 2.58 m |
| `B_ANTI=0.63` | 2: EasyStar upset bank 12.3 [0, 3], 1° rudder bank 23.8 [3, 20] | 0 | with `B_IXX_SCALE=1.32 B_IYY_SCALE=1.14 B_DOWNWASH_LAG=1`: 0; 2.41 to 2.60 m |
| `B_ANTI=0.69` | 2: 8.8 [0, 3], 22.0 [3, 20] | 0 | with `B_IXX_SCALE=1.27 B_IYY_SCALE=1.04 B_DOWNWASH_LAG=1`: 0; 2.42 to 2.61 m |
| `B_WARP_DEG=0.5` | 11 | 3: 50 cm throw; EasyStar fallback sink 2.298, survives | 0; 2.48 to 2.71 m |
| `B_WARP_DEG=-0.5` | 12 | 2: 50 cm throw; EasyStar fallback survives | not run |
| `B_FIN_DEG=1` | 13 | 1: 50 cm throw | 1: "circle: least bank −10.072 [−10, 5]"; 2.38 to 2.62 m |
| `B_FIN_DEG=-1` | 11 | 2: 50 cm throw; EasyStar fallback survives | not run |
| `B_BLEND_DEG=12`; `B_POST_FLOOR=0.8`; both with floor 0.9 | 0 | 0 | 0 (blend 12, floor 0.9); 2.41 to 2.58 m |
| `B_IXX_SCALE=1.32` | 0 | 0 | 0 in an earlier run whose output was not kept; covered by the combined runs in the `B_ANTI` rows |
| `B_DOWNWASH_LAG=1` | 2, both artefacts of the probe (see below) | 0 | 0 in an earlier run whose output was not kept; covered by the combined runs in the `B_ANTI` rows |
| `B_TORQUE=0.0116`; `0.0163` | 3 each: both climb rates and the 50 cm climb power | 0 | 0 |
| `B_TORQUE=0.003`; `0.006`; `0.009` | climb 1.07/0.48; 0.87/0.41; 0.68/0.31 m/s: FAIL | not run | not run |
| `B_THRUST_Z=0.06` | 2: 50 cm climb 0.98 m/s and power | 0 | 2, both on the 50 cm glider ("level: highest speed 1.475 [0.9, 1.47]", "glides: lowest speed 0.751 [0.8, 1.1]") |
| `B_THRUST_Z=0.03` | not run | not run | 0 |
| `B_IYY_SCALE=2.1 B_IZZ_SCALE=1.43` | 1: EasyStar climb 0.31 | 2: EasyStar fallback sink 2.19, survives | 0 |
| `B_IYY_SCALE=1.3`; `1.6`; `2.1` | 0; 1 (EasyStar climb −0.09); 1 | 0; 0 (EasyStar sink 1.41); 2 | not run |
| `B_IYY_SCALE=2.1 B_BLEND_DEG=12 B_POST_FLOOR=0.9` | 0 | 0 | not run |
| all three moments times 0.7 | 0 | 0 | 0 |

### Caveats on the probes

- `B_DOWNWASH_LAG=1` makes two `aircraft_test` lines fail ("track error after removing wind drift" 0.27 m, "2 ms against 0.5 ms step" 0.018 m). Both come from how the probe stores the lagged downwash (outside the state, advanced once per step), not from the physics.
- A first version of `B_ANTI` scaled the antisymmetric part of C_L instead of speed·C_L and left L_r unscaled; it wrongly made the EasyStar spirally unstable. It was caught by `p17` and replaced; every number in this report is from the corrected version.
- `p04` prints an "inverted" branch for large nose-down elevator; the best-glide and minimum-sink lines are restricted to the upright, unstalled branch.
- The softer stall (12°, floor 0.9), the asymmetries (0.5°, 1°), Q/T and the thrust-line heights are illustrative values, not measurements. The findings rest on how strongly the results move, not on these values being right.
- Not run: a spin with a true post-stall yawing model (the model has no section data past 45° beyond a plate), ground effect, gust response in closed loop.
