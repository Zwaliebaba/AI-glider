# Specialist A: aerodynamic and propulsion model

Repository at HEAD b1a6712, not modified (`git status` clean after the work). Everything below was measured on a byte-identical copy of `sim/src/aircraft.c` (output bit-identical to the prebuilt library) or on a patched copy whose switches, when none is set, reproduce the library to 7.5e-15. All files are in `/work/realism-review/A/`; file names below are relative to it.

Sources: the UIUC site answered 403 and the GitHub search 502, so no published table or figure was opened in this session. Every literature number below is marked "from memory, unverified". Numbers marked "lattice" come from a vortex-lattice program written here (`vlm.py`); "NeuralFoil" is a neural surrogate of XFoil run here: computed, not measured.

Units SI; angles in degrees unless stated; derivatives per radian. "50 cm" is `aircraft_50cm_config`, "EasyStar" is `aircraft_easystar_config`.

## 1. Verdict

- **Pilot practice:** trustworthy for gliding, turning and trimming at normal speeds. Misleading in four things a pilot would carry to the field: the stall and the flare (far too violent), aileron near the stall (reverses in the model), the throttle position for level flight (0.16 to 0.31 in the model, about 0.5 to 0.7 expected), and for the EasyStar the pitch response to power (the model slows down and noses up; the high motor does the opposite).
- **Software verification:** logic and sequencing tests stand. Two pass verdicts of the 50 cm glider rest on model errors: its bank loop passes only because roll damping is 1.9 times too high (60 failures with corrected damping), and height hold in 4 m/s wind passes only at full-charge thrust (37 failures at end-of-charge thrust). No EasyStar autopilot check changed verdict under any of 14 variants.
- **Design numbers:** glide speed and sink follow the drag guesses and hold to about ±10 to 15%. Not to be taken from the model yet: tail incidence (off by 1.0 to 1.6°), static margin (0.16 c modelled, about 0.22 c by lifting-surface theory), climb rate and power (static thrust assumes a drive efficiency above the project's own range), throttle settings.

## 2. Findings

### A1

- **ID:** A1
- **Title:** Wing strips ignore each other, so roll damping is 1.7 to 1.9 times too high and the 50 cm bank loop only appears stable
- **Class:** wrong magnitude
- **Where:** `sim/src/aircraft.c:79-81` (`finite_lift_slope`), `:108` (the whole-wing slope given to each of the 12 strips), `:188-221` (each strip's lift depends on its own angle only)
- **Now:** wing-alone roll damping Clp = −0.724 (50 cm) and −0.809 (EasyStar); aileron power Clδa = 0.317 (EasyStar); all six strips of a half wing carry the same lift coefficient; roll time constant 0.021 s and 0.030 s.
- **Reality:** a left-right antisymmetric load is relieved by its own trailing vortices more than a symmetric one, and load falls off towards the tip. Lattice on the same planform and dihedral break, section slope 2π: Clp = −0.376 and −0.485; Clδa = 0.192; loading from 1.22 at the root strip to 0.56 at the tip strip (EasyStar 1.17 to 0.61). The lattice reproduces Helmbold's lift slope within 6% on flat wings of aspect ratio 4, 6 and 8; elliptic lifting line gives Clp −0.418 and −0.491 (both formulas from memory, unverified).
- **Effect:** roll damping too high by a factor 1.93 (50 cm) and 1.67 (EasyStar); aileron power by 1.65; roll time constants should be 0.038 s and 0.050 s. Steady roll rate per degree of aileron is unchanged (both scale alike). With the lattice-coupled wing the stock `autopilot_test` gives 60 failures, all 50 cm: circle bank error −33 to +55° in still air (band ±5°), level bank −31 to +77° in 2 m/s wind (band ±9°), rescue "largest bank after 4 s" 55 to 65° (band 20 to 40°), sensor faults "largest bank" 79 to 85° (band 0 to 15°). EasyStar: 0 failures.
- **Evidence:** `vlm.py` → `vlm.out`; `p04_wingonly.out`; `variant_lattice.out`. Isolation with `p11_bankloop.cpp` (same procedure as `holds()` in the stock test, seed 1): scaling only the roll-rate part of the strip angles, the 50 cm passes at 0.8, sits on the limit at 0.7 (−13.1° against ±13° in 4 m/s wind) and fails at 0.6 (level bank −18 to +17° against ±9° in 2 m/s wind) (`p11_clp.out`); the lattice wing with Clp scaled back to the code's value passes (−3.0 to +2.6°) (`p11_lattice.out`); gain sweep on a scratch copy of `control.c`: with the lattice wing `rudder_per_roll` 0.25 (shipped) fails, 0.20 fails in wind (±22° against ±13° at 4 m/s), 0.15 and 0.125 pass; with the code's wing 0.40 passes and 0.50 fails (`p11_gain.out`). Modes: `p14_modes.out`.
- **Touches:** D4 (50 cm `rudder_per_roll` 0.25: gain margin about 1.6 to 2 in the model, below 1 with lattice damping; about 0.125 to 0.15 is indicated), D6, D7 and D9 for the 50 cm, D14 (the Ranger 600 has ailerons, whose power the model overstates 1.65 times). D1 is not touched: 1° of rudder gives 9.7° of bank in the code and 10.8° with the lattice wing (EasyStar 15.7° and 19.2°, band 3 to 20°).
- **Change:** in `aircraft_init` compute a 12×12 influence matrix (one horseshoe vortex per strip, bound at the quarter chord, control point at three quarters, section slope 2π) and take each strip's attached lift as Σ G_ij·(α_j − α0) instead of slope × own angle; stall blend, drag and moments stay. No new parameter: the matrix follows from span, chord and dihedral. Stop-gap of five lines: multiply the left-minus-right part of the strip angles by 0.52 (50 cm) and 0.60 (EasyStar).
- **Test:** new `aircraft_test` case: wing-alone Clp from an imposed roll rate within ±10% of −0.38 (50 cm) and −0.49 (EasyStar). Then `autopilot_test` must pass after the gain is lowered, and still pass with that gain times 1.5.
- **Effort:** M (stop-gap S)
- **Confidence:** high for the damping ratio. Medium for the gain at which the real glider oscillates: servo and sensor lags are outside my brief, and two further effects I only estimated push the same way (air moving with the wing adds 27 to 32% to roll inertia by strip estimate; lift needs time to build up).

### A2

- **ID:** A2
- **Title:** Thrust does not fall with battery voltage; at end-of-charge thrust the 50 cm glider climbs at 0.75 m/s and loses height hold in 4 m/s wind
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c:159-162` (`thrust`), `:164-170` (`aircraft_power`); battery is an energy counter only: `simulator/src/flight.cpp:22, 83-84, 130`
- **Now:** static thrust 0.75 N and 8 N at any state of charge until the energy is used up, then zero. Full-throttle hands-off climb 2.27 m/s (50 cm) and 4.58 m/s (EasyStar).
- **Reality:** a drive without speed governor turns in proportion to voltage, and thrust goes with speed squared. A lithium cell falls from 4.2 V to about 3.4 to 3.5 V under load late in the charge (from memory, unverified; `Design/small-glider.md:93` itself names 3.5 V under load): thrust × 0.66 to 0.69, zero-thrust speed × 0.81 to 0.83.
- **Effect:** with static thrust × 0.65 and zero-thrust speed × 0.81: 50 cm climb 2.27 → 0.75 m/s and level throttle 0.31 → 0.62; EasyStar 4.58 → 2.30 m/s and 0.16 → 0.28. Stock tests: `aircraft_test` 3 failures, `flight_test` 1 (height after 20 s of climb 11.6 m, band 15 to 80), `autopilot_test` 37 failures, all 50 cm in 4 m/s wind: in 2 of 5 seeds the flight ends ("still flying" 0), "stick back climbs" fails in 5 of 15 runs, level height −9.4 m (band −4.5). Rescue height lost 2.5 → 4.8 to 5.6 m.
- **Evidence:** `variant_battlow.out` and `.out.full`; `p08_variants.out`; `p17_estimates.out` item 9.
- **Touches:** D10 (climb 2 to 4 m/s holds only on a fresh battery), D6 (50 cm in 4 m/s wind), D4 (`max_climb` 1.2 m/s exceeds what is then available), D7 (height lost doubles, still inside 15 m).
- **Change:** carry a voltage ratio r in the aircraft state (1 at full charge): static thrust × r², zero-thrust speed × r; r from open-circuit voltage against charge used minus resistance × current, in `flight.cpp`. Two parameters per pack (capacity, internal resistance), both from a bench discharge.
- **Test:** `autopilot_test` "holds" repeated at 20% charge left; `aircraft_test` climb band at r = 0.81.
- **Effort:** S plus one bench discharge
- **Confidence:** high on direction and rough size; medium on the factors (cell resistance not known).

### A3

- **ID:** A3
- **Title:** The stall is a lift collapse of half within 3.5°, so the model cycles violently where a foam wing mushes
- **Class:** wrong magnitude
- **Where:** `sim/src/aircraft.c:144-157` (`coefficients`): blend over 3° (line 147) to 1.1·sin 2α clamped at 0.8 (line 146); same limit for negative angles (line 149)
- **Now:** wing section lift 0.914 at 8°, 0.447 at 12° (50 cm, Re 44 000): −53% within 3.5° of the peak at 8.5°; EasyStar 0.967 at 8°, 0.412 at 11°. Whole aircraft: −39% (50 cm) and −49% (EasyStar) within 4° after the first peak. All strips stall at the same angle. Negative stall mirrored (−0.914 at −16°). No hysteresis, no Reynolds effect on maximum lift.
- **Reality:** thin flat and cambered plates at Re 60 000 to 200 000 keep lift nearly level after the stall (Pelletier and Mueller, Journal of Aircraft 37(5), 2000, lift curves; from memory, unverified). NeuralFoil: 4% cambered plate at Re 44 000 loses 15% in the 3° after its peak of 1.13; Clark Y at Re 113 000 loses 4%. A coupled wing also stalls root first, which alone softens the whole-aircraft drop to −18% and −28% (`var_polar/`).
- **Effect:** up elevator held at +3° to +5° (the slowest steady glide needs +2.0° and +2.5°): the model does not settle; 50 cm speed 3.9 to 8.7 m/s, pitch −42 to +28°, sink up to 4.8 m/s; EasyStar 4.1 to 14.2 m/s, pitch −62 to +43°, sink up to 8.9 m/s. With a 12° blend the 50 cm settles at 5.1 to 5.4 m/s and 0.5 to 1.1 m/s sink. The EasyStar needs the root-first stall as well: with the 12° blend alone it still cycles at +5° (pitch −23 to +16°); with the lattice-coupled wing and the coded 3° blend it settles (pitch +1 to +2°, sink 0.66 to 0.77 m/s). Flare from 1 m with +4° to +6°: the 50 cm reaches the ground at 2.6 m/s sink, nose 20° down; with the 12° blend 1.3 m/s, nose 7° down. Stock tests do not notice: 0 failures for the 12° blend.
- **Evidence:** `p01_polar.out`; `p12_stall.out`, `p12_stall_lattice.out`; `var_polar/` comparison; `p10_neuralfoil.out`; `variant_stallwide.out`, `variant_cmstall.out`.
- **Touches:** D12 and D13 (what the pilot learns about slow flight, stall and flare), D11 (stall speed 5.07 m/s itself is sound for the assumed maximum lift; the behaviour below it is not). D8 is not touched: throw distance 16.9 to 18.5 m across all variants (band 8 to 30).
- **Change:** widen the blend from 3° to about 12° (one constant); strips then stall at their own loading once A1 is in. Give the negative side its own limit. Blend width and maximum lift are only guessed today; one slow deceleration to the stall in a stage-3 log gives both.
- **Test:** `aircraft_test`, 50 cm: +5° elevator held 30 s from the trimmed glide keeps pitch within ±10° and sink below 1.5 m/s (now −38 to +27° and 4.4 m/s); both airframes: whole-aircraft lift 4° past the peak at least 0.8 of the peak (now 0.61 and 0.51).
- **Effort:** S
- **Confidence:** medium-high that the collapse is too sharp for a thin foam wing; low on the post-stall level until logs exist.

### A4

- **ID:** A4
- **Title:** Downwash at the tail is taken at its far-wake value, 27 to 39% too strong, which sets tail incidence and static margin wrongly
- **Class:** wrong magnitude
- **Where:** `sim/src/aircraft.c:202` (`downwash = 2 * wing_lift / (π AR)`)
- **Now:** downwash gradient 0.586 (50 cm) and 0.456 (EasyStar); downwash in the trimmed glide 5.50° and 3.58°; static margin 0.157 c and 0.114 c.
- **Reality:** that expression is the limit far behind an elliptic wing. At the tail, 2.3 and 2.7 chords behind: lattice 0.42 and 0.36 in the wing plane (50 cm: 0.35 to 0.54 within ±0.3 chord of it); DATCOM form 4.44·(K_A·K_H)^1.19 gives 0.46 and 0.36 (from memory, unverified). Lattice wing plus tail: static margin 0.215 c and 0.131 c.
- **Effect:** with downwash × 0.72 and the coded 1.4° incidence, the neutral glide is at 7.37 m/s instead of 5.90 (50 cm, +25%) and 9.79 instead of 8.16 (EasyStar, +20%). The incidence that restores the speed is −0.17° and +0.39°. Then: static margin 0.228 c and 0.156 c; 2° of down elevator gives 6.81 m/s instead of 7.53 (50 cm); 2.5° ("10% of trim") takes the EasyStar to 10.7 m/s instead of 13.2. `aircraft_test`: "5 deg rudder: spiral dive airspeed" 11.4 m/s fails its band 12 to 30. Tail size: in the code a 0.0070 m² tail gives 8.5 m/s at −2° and 15.0 m/s at −3°; with × 0.72 it gives 7.0 and 8.0 m/s.
- **Evidence:** `vlm.out` (downwash rows), `p17_estimates.out` item 2, `p08_variants.out`, `p18_trim_elev.out`, `p19_tail_size.out`, `variant_downwash.out`.
- **Touches:** D3 (the 1.4° incidence is model-dependent to 1.0 to 1.6°; the criterion "2° of elevator must not dive" is two to three times more sensitive in the model than lifting-surface theory gives, so 0.0125 m² errs on the safe side), D12 ("10% trim: 8 to 13 m/s" would be 8 to about 11), D14.
- **Change:** a `downwash_factor` per airframe in `AircraftConfig` multiplying line 202 (0.72 to 0.79 from lattice or DATCOM), then refit `tail_incidence` to the wanted trim speed. Source today: computed from geometry. Stage-3 logs give it directly: elevator against trimmed speed.
- **Test:** `aircraft_test`: static margin from a ±0.5° pitch perturbation between 0.19 and 0.24 c (50 cm); 2° down elevator between 6.5 and 7.3 m/s.
- **Effort:** S
- **Confidence:** medium-high: two independent methods agree within 10%; tail height relative to the wake on the real airframes is not known.

### A5

- **ID:** A5
- **Title:** Thrust is proportional to throttle with a fixed zero-thrust speed, so level flight needs two to three times less throttle than it should
- **Class:** defect
- **Where:** `sim/src/aircraft.c:159-162`
- **Now:** T = T0·throttle·(1 − V/V0). Level flight: throttle 0.312 at 6.4 m/s (50 cm), 0.156 at 8.4 m/s (EasyStar). At 10% throttle and cruise speed the propeller still pulls (+0.038 N and +0.49 N).
- **Reality:** a fixed-pitch propeller's thrust goes with speed of rotation squared and reaches zero at a fixed advance ratio, so the zero-thrust airspeed is proportional to rotation speed: T = T0·x·(x − V/V0), x the fraction of full rotation speed (x = throttle, or throttle = d·x² + (1 − d)·x with motor droop d of 0.2 to 0.3). Same T0 and V0 at full throttle. (Blade-element result; UIUC propeller data show thrust coefficient falling nearly linearly to zero with advance ratio; from memory, unverified.)
- **Effect:** level throttle 0.65 to 0.71 (50 cm) and 0.48 to 0.56 (EasyStar). Below x = V/V0 (0.49 and 0.38 at cruise) the propeller brakes: −0.03 N and −0.25 N at 10% throttle. At the controller's cruise throttle (0.33 and 0.16) the aircraft descends at 1.2 m/s instead of flying level. Climb per unit throttle 5.2 to 6.0 m/s (code 3.08, controller assumes 3.03) and 6.7 to 7.0 m/s (code 5.59, controller 5.56). Stock tests: 0 failures (the throttle integrator absorbs the offset); rescue height lost 2.5 → 5.0 m (EasyStar) and 3.3 m (50 cm).
- **Evidence:** `p07_prop.c` → `p07_prop.out`; `variant_thrustlaw.out` and `.out.full`.
- **Touches:** D4 (`cruise_throttle` 0.33 and 0.16 → about 0.67 and 0.50; `throttle_per_climb` 0.33 and 0.18 → about 0.18 and 0.15), D10 ("EasyStar level at about 15% motor" → about 50%), D12 and D13 (throttle position the pilot learns), D7 (margin halves for the EasyStar).
- **Change:** replace the two lines by the x·(x − V/V0) form with the throttle-to-x map; `static_thrust` and `zero_thrust_speed` keep their meaning. One new parameter, droop d: 0.2 guessed; bench: rotation speed against throttle.
- **Test:** `aircraft_test`: static thrust at half throttle between 0.25 and 0.35 of full; thrust at 10% throttle at cruise speed not positive; EasyStar level throttle between 0.45 and 0.60.
- **Effort:** S
- **Confidence:** high on the form; medium on the numbers, because V0 (13 and 22 m/s) is itself a guess.

### A6

- **ID:** A6
- **Title:** Static thrust assumes a drive efficiency above the project's own range, and the final aircraft's 65 mm propeller cannot give 0.75 N at 3 A
- **Class:** uncertain parameter
- **Where:** `sim/src/aircraft.c:38-41` and `:70-73`; `Design/small-glider.md:16, 41, 55, 109`; `sizing/sizing.py` (efficiency 0.30 to 0.45)
- **Now:** 50 cm: 0.75 N static from 9.75 W through a 100 mm disc: battery-to-wake efficiency 0.48 against the ideal 4.68 W. EasyStar: 8 N from 152.7 W through 178 mm: 0.60 against the ideal 91.6 W. Full-throttle climb 2.27 and 4.58 m/s.
- **Reality:** the sizing script uses 0.30 to 0.45. At that efficiency 154 W through 178 mm gives 5.1 to 6.6 N. The final aircraft carries a 65 mm propeller and climbs on "about 3 A from one cell" (11.1 W): 0.45 to 0.61 N static for efficiency 0.30 to 0.48; 0.75 N through 65 mm needs 15 to 24 W.
- **Effect:** 50 cm full-throttle climb 2.27 → 1.68, 1.38, 0.98 m/s for static thrust 0.61, 0.54, 0.45 N (test band 2 to 4; controller `max_climb` 1.2). EasyStar with −20% thrust: 4.58 → 3.59 m/s. The zero-thrust speed is a guess with equal leverage: +35% gives +0.58 m/s (50 cm). Level-flight power 3.14 W lies inside the sizing band 2.7 to 4.1 W.
- **Evidence:** `p15_prop65.out`, `p16_climb_vs_thrust.out`, `p13_sensitivity.out`, `p07_prop.out`.
- **Touches:** D10 (climb 2 to 4 m/s on 7 to 10 W), D14 (a 100 mm propeller standing in for 65 mm), D4 (`max_climb`).
- **Change:** no code beyond A5. Replace three numbers per airframe by bench values: thrust on a scale against current and voltage at five throttle settings, with rotation speed. Until then carry a low case (0.50 N, 65 mm disc) through the tests beside the nominal one.
- **Test:** `aircraft_test` climb band and `autopilot_test` "holds" in 4 m/s wind evaluated for the low case as well.
- **Effort:** S (half a day on the bench)
- **Confidence:** high that 0.75 N and 8 N sit at or beyond the optimistic edge; the true values are only guessed until measured.

### A7

- **ID:** A7
- **Title:** EasyStar: the high thrust line is left out, so power changes speed and pitch with the wrong sign
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c:182` (thrust along body x through the centre of gravity, no moment); stated in `simulator/README.md` under Limits
- **Now:** neutral elevator, throttle 0 → 1: speed falls from 8.16 to 6.99 m/s (1.07 × stall), pitch 42.7°, climb 4.58 m/s. Elevator to hold 8.4 m/s at full throttle: −0.96°.
- **Reality:** the motor sits on a pylon above the wing; thrust line roughly 0.05 to 0.10 m above the centre of gravity (not measured; from memory of the type, unverified).
- **Effect:** 0.05 m: hands-off speed rises to 11.9 m/s at full throttle, elevator to hold 8.4 m/s +5.0° (20% of travel). 0.10 m: 13.9 m/s, +11.0° (44% of travel), hands-off climb 2.99 m/s. Stock tests: 0 failures for both. The model's own hands-off full-power state sits at 1.07 × stall and diverges in roll (bank −0.06° at 45 s, −48° at 55 s); `aircraft_test` samples the climb at 40 s. Not sized: the propeller jet (8.3 times free-stream dynamic pressure over a 146 mm core at 7 m/s and full throttle, by momentum theory) passing the fin and tailplane.
- **Evidence:** `p09_power_effects.out`, `p03_fullthrottle.out`, `p03_fullthrottle_downwash.out`, `variant_thrustz05.out`, `variant_thrustz10.out`, `p17_estimates.out` item 4.
- **Touches:** D13 (a full-power launch needs up elevator; the model teaches the opposite), D10 (climb number), D12 (trim guidance on motor and speed).
- **Change:** `thrust_line_above_cg` in `AircraftConfig`; pitching moment −= thrust × height. Three lines. Value: a ruler on the balanced airframe.
- **Test:** `aircraft_test`: EasyStar hands-off speed at full throttle above the glide speed; elevator to hold glide speed at full throttle between +3° and +12°.
- **Effort:** S
- **Confidence:** high on the sign, medium on the size.

### A8

- **ID:** A8
- **Title:** 50 cm: no propeller reaction torque, so the hands-off powered climb stays straight when it would roll into a turn
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c:182-184` (no moment about the thrust axis)
- **Now:** full throttle, hands off: wings level, climb 2.27 m/s.
- **Reality:** torque per thrust = C_P·D/(2π·C_T), about 0.05 to 0.13 D: 5 to 13 mm for a 100 mm propeller, 3 to 8 mm for 65 mm (coefficients typical of small propellers, from memory, unverified).
- **Effect:** with 8 mm (3.4 mN·m at 0.43 N): bank −23° after 2 s and −38° after 5 s, climb 0.85 m/s after 10 s; `aircraft_test` "full-throttle climb rate" 0.74 m/s fails its band 2 to 4. Rudder that holds wings level: 2.1° (8% of travel) with 1.4° of sideslip; 1.0° for 4 mm, 3.1° for 12 mm. `autopilot_test`: 0 failures, the rudder loop absorbs it.
- **Evidence:** `p09_power_effects.out`, `variant_torque.out`, `p17_estimates.out` item 6.
- **Touches:** D13 (a powered hand launch rolls left), D8 if the throw is under power, D10 (the hands-off climb figure). D1 is not touched (motor off).
- **Change:** `torque_per_thrust` in `AircraftConfig`; rolling moment −= spin direction × thrust × that length. Three lines. Value from propeller data or from motor current and rotation speed on the bench.
- **Test:** `aircraft_test`: full-throttle climb held wings-level with at most 4° of rudder; hands-off bank after 2 s between 5° and 35°.
- **Effort:** S
- **Confidence:** medium-high.

### A9

- **ID:** A9
- **Title:** A deflected surface shifts the angle under an unchanged lift limit, so ailerons reverse near the stall; the controller's aileron limit encodes this and no test reaches it
- **Class:** defect
- **Where:** `sim/src/aircraft.c:198-200, 203, 206` (deflection added to the angle), `:147-149` (same limit whatever the deflection); `flight/src/control.c:12-13` (`MAX_AILERON = 0.4`, "More would stall the wing tip whose aileron goes down")
- **Now:** EasyStar at 7.0 m/s (1.07 × stall): 6° of aileron gives 38% of the linear rolling moment, zero at 9.3°, reversed from 10° to 14°; a 10° step rolls the wrong way, −10.2° after 0.5 s. At 7.5 m/s a 16° step gives 5.4°/s after 0.1 s where 12° gives 45.6°/s. At 8.4 m/s the moment is linear to 12° and 40% lower at 22°. Elevator (50 cm, 6.4 m/s): pitching moment peaks at +17° and is 36% lower at +22°; down elevator reverses beyond −22°.
- **Reality:** a plain flap going down raises the section's maximum lift by roughly half or more of its lift increment (from memory, unverified), and loss past the stall is gradual (A3). Aileron effectiveness fades near the stall; a reversal at 10° and 1.07 × stall is the model's.
- **Effect:** with either remedy alone the 10° step at 7.0 m/s rolls the right way: +33° after 0.5 s with the limit shifted by 60% of the flap's increment, +13° with the 12° blend. `autopilot_test` gives identical numbers with `MAX_AILERON` 0.4 and 1.0, on the code's model and on the remedied one: no scenario reaches the limit.
- **Evidence:** `p05_controls.out`, `p06_rollstep.out`, `p06_rollstep_var.out`, `gain_base_default.full`, `gain_base_ail10.full`, `gain_flap_ail10.full`, `variant_flap.out`, `variant_flapstall.out`.
- **Touches:** D4 (aileron limited to 0.4 "or the tip stalls"), D7 (roll authority for the rescue at low speed), D12 and D13 (aileron in slow flight).
- **Change:** in `coefficients` take the flap's lift increment as an argument and move the limit by 0.6 of it, signed (ten lines); or rely on A3's wider blend. Then set `MAX_AILERON` from a test that reaches it.
- **Test:** `aircraft_test`: EasyStar 10° aileron step at 1.07 × stall, bank after 0.5 s above +5°. `autopilot_test`: rescue from 50° bank entered at 0.9 × cruise speed.
- **Effort:** S
- **Confidence:** medium-high.

### A10

- **ID:** A10
- **Title:** The stopped propeller has no drag in the glide
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c:159-162` and `:183` (zero thrust at zero throttle; `body_drag_area` 0.016 S and 0.018 S, i.e. 8.8 and 50 cm²)
- **Now:** glide ratio 6.83 (50 cm) and 9.79 (EasyStar); sink 0.855 and 0.829 m/s.
- **Reality:** a stopped fixed propeller adds a drag area of about 0.6 to 1.0 of its blade area: 6.5 to 10.8 cm² for 100 mm, 2.7 to 4.6 cm² for 65 mm, 21 to 34 cm² for 178 mm (blade chord 12% of diameter assumed; only guessed). A folding one adds nothing; a windmilling one more.
- **Effect:** +8 cm² on the 50 cm: sink 0.978 m/s (+14%), glide ratio 5.95; `aircraft_test` "glide ratio" fails its band 6.5 to 9.3 and "5 deg rudder: spiral dive airspeed" 11.7 m/s fails 12 to 30. +25 cm² on the EasyStar: sink +13%, glide ratio 8.63. For the 65 mm propeller about +5 to 8%.
- **Evidence:** `p08_variants.out`, `variant_propdrag.out`, `p17_estimates.out` item 7.
- **Touches:** D2 (descent rate and time in the radio-loss circle), D10 (endurance where gliding counts), the sizing glide-ratio band.
- **Change:** `stopped_propeller_drag_area` applied when thrust is not positive (with A5 the braking at low throttle follows by itself); or state in the comment that `body_drag_area` includes it. Value from the propeller fitted.
- **Test:** `aircraft_test` glide-ratio band evaluated with it.
- **Effort:** S
- **Confidence:** medium: depends on the propeller fitted.

## 3. Sound

- **Geometry and signs.** Lift perpendicular to the local flow, dihedral, aileron, rudder and pitch-axis signs all check out. Dihedral effect at trim lift is within 8 to 18% of the lattice (Clβ −0.248 against −0.210 for the 50 cm; −0.149 against −0.138 for the EasyStar): the strips over-predict the dihedral part and lack the sideslip loading of a flat wing, and the two nearly cancel. Yaw-roll cross terms Clr and Cnp are within 11 to 33% (`vlm.out`).
- **Whole-wing lift slope** is 8 to 9% above the lattice (4.18 against 3.84; 4.77 against 4.41): about 0.5° of trim angle.
- **Drag at trim.** Span efficiency 0.85 against the lattice's inviscid 0.99 leaves a viscous lift-dependent term of 0.012 (50 cm) and 0.008 (EasyStar) × CL², equal to the drag rise NeuralFoil computes for a cambered plate at CL 0.9 (0.009). Profile drag after Reynolds scaling is 0.0299 at Re 44 000 and 0.0186 at 113 000; NeuralFoil's cambered plate gives 0.0234 to 0.0253 and 0.0153: the model is 20 to 25% on the cautious side. Over the repository's own ranges for profile and body drag the glide ratio moves 6.4 to 7.3 (50 cm) and 9.2 to 10.8 (EasyStar) (`p13_sensitivity.out`).
- **Zero-lift angle −4° and pitching moment −0.08** agree with computed sections (−3.0° for Clark Y; −0.067 to −0.114) and are trimmed out by the tail in any case.
- **Stall speed for the assumed maximum lift.** Slowest steady glide 5.07 m/s (50 cm) and 6.59 m/s (EasyStar); ±15% on maximum lift moves it to 5.51 and 4.72 m/s (∓8%).
- **Control power in the linear range.** 0.55 as angle shift per degree of elevator or rudder matches thin-aerofoil theory for a 35 to 40% chord surface with a 0.75 viscous factor; 0.35 for ailerons matches 15% chord (`p17_estimates.out` item 8).
- **Decisions that survive every variant.** D1: 1° of rudder gives 9.0 to 10.8° of bank on the 50 cm across 15 model variants (band 3 to 15°). D8: throw distance 16.9 to 18.5 m (band 8 to 30). D7 for the EasyStar: height lost in the rescue at most 5.0 m. EasyStar autopilot checks: no verdict changed in any variant.
- **Power model form.** Momentum-theory power divided by one efficiency is the right form; cruise power 3.14 W (50 cm) lies inside the sizing script's 2.7 to 4.1 W.

## 4. Not worth modelling yet

- Fuselage side force and nose-up moment: neutral point forward by 1.1 to 1.3% chord, weathercock stability −12 to −14% (fuselage sizes assumed).
- Ground effect: total drag −3% with the 50 cm wing 10 cm above ground, −11% at 5 cm; EasyStar −6% at 20 cm, −15% at 10 cm; acts in the last tenths of a second.
- Downwash lag: phugoid damping ratio 0.149 → 0.172 (50 cm), short period stays heavily damped (0.83 → 0.98 for the EasyStar); neither pilot nor autopilot can see it.
- Loss of dynamic pressure at the tail: at a ratio of 0.8 the static margin falls 0.157 → 0.120 c and elevator power 20%; the ratio is only guessed and it opposes A4. Wait for logs.
- Centre of pressure moving aft in the stall: the whole aircraft already breaks nose-down (Cm −0.035 at 6°, −0.345 at 10°) through the collapsing downwash; an added shift of 0.15 chord changed no test and no flown number.
- Mirrored negative stall (−0.914 at −16°): reached only below −16° wing angle, outside all tests and normal flying.
- Deep-stall level: drag 1.8·sin²α and a lift plateau of 0.8 are two-dimensional plate values; a finite plate of this aspect ratio has about 1.2 and 0.6 (Hoerner/Lindenburg form, from memory, unverified): 35 to 50% high above about 25°, which only a tumbling launch reaches.
- Extra profile-drag rise with lift beyond what span efficiency 0.85 already holds: +0.02·CL² would cost +9 to 12% sink; only guessed. Wait for glide logs.
- Reynolds effect on maximum lift and stall hysteresis: unknown for this foam wing; ±15% maximum lift is ∓8% stall speed. Wait for logs.
- Gyroscopic moment of the propeller: 0.9 mN·m of yaw at a pitch rate of 1 rad/s, the moment of 1.1° of rudder (50 cm, propeller mass assumed 1 g).
- Fin height above the centre of gravity: 9% (50 cm) and 5% (EasyStar) of the dihedral effect.

## 5. Leads

1. **Strips independent, finite-wing slope, own induced drag.** Confirmed, and it is the most material finding (A1). Span loading uniform against 1.22 → 0.56 (root to tip); roll damping × 1.93 and × 1.67; stall order: all strips together in the code, root first in the lattice (root strip at its limit when the wing is at 0.82 to 0.85 of it). Induced drag itself is sound (lattice span efficiency 0.99 to 1.00 against the code's 0.85 including viscous drag). `vlm.out`, `p04_wingonly.out`.
2. **Stall model.** Confirmed too sharp (A3): −53% of section lift within 3.5°. Symmetric maximum lift confirmed, immaterial. No hysteresis, no Reynolds dependence: confirmed absent, not worth modelling yet. `p01_polar.out`, `p12_stall.out`.
3. **Profile drag constant with angle before the stall.** Corrected: true of the section term, but span efficiency 0.85 carries a viscous CL² part that matches the computed section drag rise; the Reynolds scaling is within 20 to 25% of computed plate values, on the cautious side. Not a finding. `p10_neuralfoil.out`, `p13_sensitivity.out`.
4. **Wing pitching moment −0.08 at all angles.** Confirmed as coded; refuted as a problem: the aircraft breaks nose-down strongly without it (part 4). `p01_polar.out`, `variant_cmstall.out`.
5. **Downwash.** Corrected: the coded gradient is 0.586 and 0.456 (not 0.61), and should be about 0.42 and 0.36 (A4). No lag and no loss of dynamic pressure: confirmed absent, not worth modelling yet. `vlm.out`, `p14_modes.out`.
6. **Tails.** Confirmed: single panels of aspect ratio 4.0 and 1.8, maximum lift 0.8, fin 0.05 m above the centre of gravity on both airframes. Tail lift slope 4.19 against lattice 3.77 (+11%). Corrected: there is a loss at large deflection, but abrupt and from the lift limit: elevator moment peaks at 17 to 19° and then falls, and the rudder is non-monotonic beyond 10° when sideslip is 10° (A9). `p05_controls.out`.
7. **Body.** Confirmed: isotropic drag area at the centre of gravity, nothing else. Estimated effects small (part 4). `p17_estimates.out` item 3.
8. **Thrust through the centre of gravity.** Confirmed, all five absences. Sized: thrust line (A7), torque (A8), stopped-propeller drag (A10), gyroscopic moment (negligible, part 4); slipstream at the tail named in A7, not sized for lack of geometry. Beyond the lead: the throttle law itself (A5) and the thrust level (A6).
9. **Battery.** Confirmed (A2): an energy counter that cuts the motor when empty; no voltage sag.

Beyond the leads, for other specialists:

- **Dynamics.** The EasyStar's hands-off full-throttle climb in the model is laterally unstable (doubling in about 0.9 s once visible); `aircraft_test` samples at 40 s, before it shows at 45 to 50 s. With lattice-level downwash it shows by 25 s and the check fails (1.69 m/s, band 2.5 to 6). `p03_fullthrottle.out`, `p03_fullthrottle_downwash.out`.
- **Dynamics.** Air moving with the wing adds 27 to 32% to roll inertia and 7% to mass by strip estimate; at one roll time constant only 0.68 to 0.76 of the steady lift has built up (two-dimensional estimate). Both lower the real bank-loop margin further than A1 alone. `p17_estimates.out` items 10 and 11.
- **Control.** `MAX_AILERON` is never reached in `autopilot_test` (A9). The `cruise_throttle` and `throttle_per_climb` values are fitted to the thrust law of A5.
- **Pilot interface.** All surfaces move ±25°. Makers' throws for trainers of this kind are roughly half that (from memory, unverified), which would halve stick sensitivity.
- **Stand-in airframe.** The 50 cm configuration represents the Ranger 600 (60 cm, about 85 g, 65 mm propeller, ailerons): the propulsion part is A6; the rest belongs to whoever holds D14.

## 6. Probes

### 6.0 Set-up and identity

All commands are run in `/work/realism-review/A/`. `R` is `/work/AI-glider` (read only), `B` is `/work/realism-review/build` (read only). `aircraft_copy.c` is a byte-identical copy of `sim/src/aircraft.c`; `access.h` includes it textually so that probes reach the static functions; `trimlib.h` holds the trim solver and finite-difference derivatives. `aircraft_var.c` is the patched copy: every change is behind a switch read from a `KN_*` environment variable, and with none set it reproduces the library. `./build.sh <probe.c> [-DVARIANT]` is the compile line below. Single thread throughout; the longest single run was the stock `autopilot_test` (27 to 78 s of CPU depending on load).

```
cmp aircraft_copy.c /work/AI-glider/sim/src/aircraft.c     # identical; sha256 62de7f050f8f9aeb...
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p00_identity.c -lm -o p00_identity                         # textual copy
gcc -std=c17 -O2 -I$R/sim/include p00_lib.c $B/sim/libglider_sim.a -lm -o p00_lib   # prebuilt library
./p00_identity > a; ./p00_lib > b; cmp a b                         # identical output (20 s of flight with moving controls and wind, both airframes)
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p00_identity.c -lm -o p00_identity_var; ./p00_identity_var        # largest relative difference to the library 7.5e-15
$B/sim/aircraft_test; $B/simulator/flight_test; $B/simulator/autopilot_test          # stock, unmodified: 0 failures each
(cd $R && git status --short | wc -l; git rev-parse --short HEAD)                   # 0 ; b1a6712
```

Stock `aircraft_test` values used as the baseline (from `variant_base.out`, which is the patched copy with no switch set and prints the same numbers):

```
### switches: 
## aircraft_test
glide matches sizing
  ok   trim airspeed (sizing: 6.2), m/s                  5.905  [5.8, 6.5]
  ok   glide ratio (sizing: 7.0 to 9.3)                  6.830  [6.5, 9.3]
  ok   roll stays zero by symmetry, deg                  0.000  [0, 0.01]
levels itself
  ok   bank 30 s after a 45 deg upset, deg               0.000  [0, 1]
rudder turns
  ok   right rudder banks right, deg                    17.682  [5, 60]
  ok   left turn mirrors right turn, m                   0.000  [0, 1e-06]
fixed rudder failsafe
  ok   1 deg rudder: bank, deg                           9.721  [3, 15]
  ok   1 deg rudder: airspeed, m/s                       6.064  [5.5, 8]
  ok   5 deg rudder: spiral dive airspeed, m/s          13.922  [12, 30]
small elevator is no dive
  ok   2 deg down elevator: airspeed, m/s                7.528  [6.5, 9]
full throttle climbs
  ok   full-throttle climb rate, m/s                     2.272  [2, 4]
  ok   full-throttle power (sizing: 7 to 10), W          8.730  [6.8, 10.2]
gliding never gains energy
  ok   largest energy gain per step, uJ                -11.591  [-1e+09, 0]
wind only shifts the track
  ok   track error after removing wind drift, m          0.000  [0, 1e-06]
step size is small enough
  ok   2 ms against 0.5 ms step after 20 s, m            0.000  [0, 0.01]
EasyStar 3 flies
[first 27 of 79 lines; the rest is in variant_base.out]
```

### 6.1 p01_polar: lift, drag and moment of sections and whole aircraft, −20 to +60°

Deliverable (a). Section coefficients straight from `coefficients()` at the flight Reynolds number of each panel; whole-aircraft CL, CD, Cm about the centre of gravity from `derivative()` at fixed speed, elevator 0 and ±25°, tail off. Full tables: `polar_section_*.csv`, `polar_aircraft_*.csv`.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p01_polar.c -lm -o p01_polar && ./p01_polar > p01_polar.out
```

```

== 50cm: section (panel) coefficients at V = 5.90 m/s ==
wing: chord 0.1100 m, Re 43924, slope 4.3633 /rad, alpha0 -4.0 deg, CLmax 0.95, cd0(Re) 0.0299, k 0.0824, cm -0.080
htail: chord 0.0559 m, Re 22322, slope 4.1888 /rad, CLmax 0.80, cd0(Re) 0.0374, k 0.0995
fin:   chord 0.0494 m, Re 19742, slope 2.9762 /rad, CLmax 0.80, cd0(Re) 0.0398, k 0.2210
wing clamp starts at alpha = +8.47 deg and -16.47 deg; fully 'plate' 3 deg beyond: +11.47, -19.47
alpha  CL_wing CD_wing  L/D   | CL_tail CD_tail
-20.0   -0.707  0.2816  -2.51 |  -0.707  0.2977
-19.0   -0.720  0.2332  -3.09 |  -0.677  0.2738
-18.0   -0.796  0.1694  -4.70 |  -0.647  0.2509
-17.0   -0.891  0.1223  -7.29 |  -0.615  0.2289
-16.0   -0.914  0.0987  -9.26 |  -0.583  0.2080
-15.0   -0.838  0.0877  -9.55 |  -0.550  0.1881
-14.0   -0.762  0.0777  -9.81 |  -0.516  0.1693
-10.0   -0.457  0.0471  -9.71 |  -0.731  0.0906
 -5.0   -0.076  0.0304  -2.51 |  -0.366  0.0507
  0.0    0.305  0.0375   8.12 |   0.000  0.0374
  5.0    0.685  0.0686   9.99 |   0.366  0.0507
  6.0    0.762  0.0777   9.81 |   0.439  0.0566
  7.0    0.838  0.0877   9.55 |   0.512  0.0635
  8.0    0.914  0.0987   9.26 |   0.585  0.0714
  9.0    0.843  0.0962   8.77 |   0.658  0.0805
 10.0    0.658  0.0932   7.07 |   0.731  0.0906
 11.0    0.497  0.1054   4.72 |   0.793  0.1012
 12.0    0.447  0.1242   3.60 |   0.676  0.1103
 13.0    0.482  0.1401   3.44 |   0.582  0.1336
 14.0    0.516  0.1572   3.29 |   0.516  0.1693
 15.0    0.550  0.1754   3.14 |   0.550  0.1881
 20.0    0.707  0.2816   2.51 |   0.707  0.2977
 25.0    0.800  0.4041   1.98 |   0.800  0.4226
 30.0    0.800  0.5326   1.50 |   0.800  0.5511
 35.0    0.800  0.6748   1.19 |   0.800  0.6933
 40.0    0.800  0.8263   0.97 |   0.800  0.8448
 45.0    0.800  0.9826   0.81 |   0.800  1.0011
 50.0    0.800  1.1389   0.70 |   0.800  1.1574
 55.0    0.800  1.2904   0.62 |   0.800  1.3089
 60.0    0.800  1.4326   0.56 |   0.800  1.4511

== easystar: section (panel) coefficients at V = 8.17 m/s ==
wing: chord 0.2050 m, Re 113353, slope 4.8327 /rad, alpha0 -4.0 deg, CLmax 1.00, cd0(Re) 0.0186, k 0.0562, cm -0.080
htail: chord 0.1061 m, Re 58648, slope 4.1888 /rad, CLmax 0.80, cd0(Re) 0.0231, k 0.0995
fin:   chord 0.1054 m, Re 58285, slope 2.9762 /rad, CLmax 0.80, cd0(Re) 0.0232, k 0.2210
wing clamp starts at alpha = +7.86 deg and -15.86 deg; fully 'plate' 3 deg beyond: +10.86, -18.86
alpha  CL_wing CD_wing  L/D   | CL_tail CD_tail
-20.0   -0.707  0.2573  -2.75 |  -0.707  0.2834
-19.0   -0.677  0.2352  -2.88 |  -0.677  0.2595
-18.0   -0.747  0.1728  -4.32 |  -0.647  0.2366
-17.0   -0.853  0.1182  -7.22 |  -0.615  0.2146
-16.0   -0.980  0.0791 -12.38 |  -0.583  0.1936
-15.0   -0.928  0.0670 -13.85 |  -0.550  0.1738
-14.0   -0.843  0.0586 -14.40 |  -0.516  0.1550
-10.0   -0.506  0.0330 -15.34 |  -0.731  0.0762
 -5.0   -0.084  0.0190  -4.44 |  -0.366  0.0364
  0.0    0.337  0.0250  13.50 |   0.000  0.0231
  5.0    0.759  0.0510  14.89 |   0.366  0.0364
  6.0    0.843  0.0586  14.40 |   0.439  0.0422
  7.0    0.928  0.0670  13.85 |   0.512  0.0491
  8.0    0.967  0.0728  13.28 |   0.585  0.0571
  9.0    0.748  0.0669  11.19 |   0.658  0.0661
 10.0    0.554  0.0746   7.42 |   0.731  0.0762
 11.0    0.412  0.0937   4.40 |   0.793  0.0868
 12.0    0.447  0.1077   4.16 |   0.676  0.0959
 13.0    0.482  0.1227   3.93 |   0.582  0.1192
 14.0    0.516  0.1389   3.72 |   0.516  0.1550
 15.0    0.550  0.1562   3.52 |   0.550  0.1738
 20.0    0.707  0.2573   2.75 |   0.707  0.2834
 25.0    0.800  0.3761   2.13 |   0.800  0.4082
 30.0    0.800  0.5046   1.59 |   0.800  0.5367
 35.0    0.800  0.6467   1.24 |   0.800  0.6789
 40.0    0.800  0.7983   1.00 |   0.800  0.8305
 45.0    0.800  0.9546   0.84 |   0.800  0.9867
 50.0    0.800  1.1108   0.72 |   0.800  1.1430
 55.0    0.800  1.2624   0.63 |   0.800  1.2946
 60.0    0.800  1.4046   0.57 |   0.800  1.4367

== 50cm: whole aircraft at V = 5.90 m/s (moments about the CG, ref S and c) ==
a_body    CL      CD     L/D     Cm   | CLtailoff Cmtailoff | Cm(e=-25) Cm(e=-10) Cm(e=+10) Cm(e=+25)
-20.0   -0.964  0.1931  -4.99  0.2090 |  -0.809  -0.1431  | -0.1993    0.0970    0.2056    0.3241
-15.0   -0.785  0.1016  -7.73  0.1863 |  -0.648  -0.1270  | -0.3180   -0.0186    0.1578    0.3027
-10.0   -0.387  0.0691  -5.60  0.1448 |  -0.283  -0.0954  | -0.3658   -0.0616    0.2715    0.2929
 -5.0    0.011  0.0603   0.19  0.0955 |   0.082  -0.0688  | -0.4200   -0.1118    0.3043    0.2770
  0.0    0.410  0.0754   5.44  0.0396 |   0.448  -0.0475  | -0.4247   -0.1681    0.2473    0.2554
  4.0    0.728  0.1046   6.96 -0.0093 |   0.740  -0.0343  | -0.3340   -0.2169    0.1972    0.2340
  5.0    0.808  0.1142   7.07 -0.0220 |   0.813  -0.0315  | -0.3170   -0.2296    0.1841    0.2282
  6.0    0.887  0.1249   7.11 -0.0349 |   0.885  -0.0290  | -0.3025   -0.2424    0.1708    0.2395
  7.0    0.876  0.1258   6.96 -0.0860 |   0.853  -0.0324  | -0.3276   -0.2937    0.1196    0.2902
  8.0    0.736  0.1221   6.03 -0.1890 |   0.672  -0.0418  | -0.3827   -0.3974    0.0172    0.3221
  9.0    0.615  0.1343   4.58 -0.2814 |   0.513  -0.0474  | -0.4297   -0.4167   -0.0746    0.2306
 10.0    0.560  0.1560   3.59 -0.3454 |   0.430  -0.0479  | -0.4601   -0.3411   -0.1381    0.1673
 11.0    0.606  0.1727   3.51 -0.3704 |   0.464  -0.0458  | -0.4718   -0.3247   -0.1632    0.1417
 12.0    0.650  0.1906   3.41 -0.3956 |   0.496  -0.0437  | -0.4835   -0.3370   -0.1883    0.1162
 13.0    0.695  0.2098   3.31 -0.4208 |   0.528  -0.0416  | -0.4887   -0.3494   -0.2135    0.0905
 14.0    0.738  0.2301   3.21 -0.4461 |   0.560  -0.0395  | -0.4905   -0.3618   -0.2387    0.0649
 15.0    0.755  0.2507   3.01 -0.4126 |   0.590  -0.0375  | -0.4927   -0.3744   -0.2640    0.0391
 20.0    0.859  0.3819   2.25 -0.3335 |   0.732  -0.0277  | -0.5078   -0.4380   -0.3918   -0.0902
 25.0    0.933  0.5236   1.78 -0.4146 |   0.774  -0.0202  | -0.5367   -0.4882   -0.3072   -0.2448
 30.0    0.950  0.6794   1.40 -0.4775 |   0.770  -0.0118  | -0.5766   -0.5142   -0.3937   -0.3785
 35.0    0.946  0.8469   1.12 -0.5031 |   0.765  -0.0026  | -0.6248   -0.5496   -0.4615   -0.3144
 40.0    0.941  1.0240   0.92 -0.5392 |   0.760   0.0063  | -0.6804   -0.5947   -0.4875   -0.3955
 45.0    0.936  1.2055   0.78 -0.5857 |   0.756   0.0139  | -0.7417   -0.6485   -0.5250   -0.4427
 50.0    0.932  1.3856   0.67 -0.6416 |   0.752   0.0192  | -0.8060   -0.7095   -0.5736   -0.4772
 55.0    0.929  1.5591   0.60 -0.7047 |   0.748   0.0212  | -0.8704   -0.7750   -0.6319   -0.5240
 60.0    0.928  1.7206   0.54 -0.7722 |   0.747   0.0192  | -0.9130   -0.8419   -0.6975   -0.5819
50cm: whole-aircraft CLmax (neutral elevator) = 0.9519 at alpha_body = 28.35 deg -> 1 g stall speed 4.978 m/s

== easystar: whole aircraft at V = 8.17 m/s (moments about the CG, ref S and c) ==
a_body    CL      CD     L/D     Cm   | CLtailoff Cmtailoff | Cm(e=-25) Cm(e=-10) Cm(e=+10) Cm(e=+25)
-20.0   -0.837  0.2113  -3.96  0.0707 |  -0.752  -0.1691  | -0.1446    0.1060    0.1587    0.2274
-15.0   -0.858  0.0812 -10.56  0.1251 |  -0.747  -0.1720  | -0.2978   -0.0467    0.0766    0.2014
-10.0   -0.410  0.0520  -7.87  0.0981 |  -0.330  -0.1164  | -0.3286   -0.0744    0.1664    0.2130
 -5.0    0.039  0.0438   0.88  0.0622 |   0.086  -0.0674  | -0.3681   -0.1108    0.2364    0.2171
  0.0    0.487  0.0565   8.62  0.0179 |   0.503  -0.0257  | -0.3001   -0.1554    0.1913    0.2136
  4.0    0.845  0.0818  10.34 -0.0230 |   0.836   0.0023  | -0.2323   -0.1966    0.1496    0.2510
  5.0    0.935  0.0902  10.37 -0.0340 |   0.920   0.0085  | -0.2352   -0.2076    0.1384    0.2773
  6.0    0.993  0.0969  10.24 -0.0543 |   0.969   0.0111  | -0.2444   -0.2280    0.1179    0.3118
  7.0    0.802  0.0917   8.75 -0.1440 |   0.752  -0.0096  | -0.2984   -0.3183    0.0285    0.2841
  8.0    0.633  0.1007   6.29 -0.2247 |   0.559  -0.0252  | -0.3446   -0.3272   -0.0517    0.2040
  9.0    0.503  0.1219   4.13 -0.2922 |   0.407  -0.0347  | -0.3810   -0.2709   -0.1188    0.1372
 10.0    0.547  0.1369   4.00 -0.3138 |   0.442  -0.0311  | -0.3898   -0.2688   -0.1404    0.1153
 11.0    0.591  0.1531   3.86 -0.3355 |   0.477  -0.0274  | -0.3963   -0.2784   -0.1619    0.0934
 12.0    0.634  0.1705   3.72 -0.3572 |   0.510  -0.0238  | -0.3960   -0.2880   -0.1836    0.0716
 13.0    0.663  0.1885   3.51 -0.3405 |   0.544  -0.0203  | -0.3959   -0.2976   -0.2052    0.0497
 14.0    0.681  0.2083   3.27 -0.2999 |   0.576  -0.0168  | -0.3961   -0.3073   -0.2269    0.0278
 15.0    0.700  0.2307   3.04 -0.2671 |   0.608  -0.0133  | -0.3966   -0.3170   -0.2487    0.0059
 20.0    0.854  0.3554   2.40 -0.2809 |   0.755   0.0034  | -0.4035   -0.3660   -0.2953   -0.1038
 25.0    0.915  0.4938   1.85 -0.3446 |   0.792   0.0148  | -0.4254   -0.3833   -0.2565   -0.2320
 30.0    0.919  0.6461   1.42 -0.3706 |   0.791   0.0266  | -0.4559   -0.4026   -0.3227   -0.2100
 35.0    0.917  0.8116   1.13 -0.3888 |   0.790   0.0400  | -0.4922   -0.4288   -0.3524   -0.2510
 40.0    0.916  0.9864   0.93 -0.4151 |   0.788   0.0538  | -0.5335   -0.4621   -0.3706   -0.3115
 45.0    0.914  1.1650   0.78 -0.4495 |   0.787   0.0665  | -0.5787   -0.5020   -0.3979   -0.3267
 50.0    0.913  1.3420   0.68 -0.4914 |   0.785   0.0770  | -0.6259   -0.5475   -0.4344   -0.3521
 55.0    0.912  1.5120   0.60 -0.5394 |   0.784   0.0839  | -0.6730   -0.5968   -0.4791   -0.3883
 60.0    0.912  1.6700   0.55 -0.5914 |   0.784   0.0863  | -0.6862   -0.6474   -0.5303   -0.4342
easystar: whole-aircraft CLmax (neutral elevator) = 1.0130 at alpha_body = 5.87 deg -> 1 g stall speed 6.551 m/s
```

### 6.2 p02_trim: trimmed glide, derivatives, trim against elevator, level flight, climb

Static trim solve (cross-checked against a 120 s simulation), stability and control derivatives by central differences, glide speed against fixed elevator, throttle for level flight, hands-off climb against throttle. Note: beyond about +2° (50 cm) and +2.5° (EasyStar) of up elevator, and beyond about −4.5°, the continuation lands on post-stall or negative-lift equilibria; those rows are real equilibria of the model but not the attached glide.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p02_trim.c -lm -o p02_trim && ./p02_trim > p02_trim.out
```

```

================ 50 cm glider ================
W = 0.7946 N, S = 0.05500 m2, W/S = 14.45 N/m2, AR = 4.545
neutral glide (static solve, ok=1): V = 5.9048 m/s, alpha_body = 3.259 deg, CL = 0.6694, CD = 0.0980, L/D = 6.830, sink = 0.8554 m/s, Re_wing = 43960
neutral glide (120 s simulation, dt 1 ms): V = 5.9048 m/s, sink = 0.8554 m/s, glide ratio = 6.830
derivatives at the neutral trim (per rad; rates per pb/2V, qc/2V, rb/2V):
  CLa = 4.5607  Cma = -0.7153  static margin -dCm/dCL = 0.1568 c  -> neutral point 0.2114 c behind the wing quarter chord, CG 0.0545 c behind it
  Cmq = -9.995  CLq = 3.627  Cmde = 1.1871 /rad (0.02072 /deg)  CLde = -0.5236
  CYb = -0.4382  Clb = -0.2721  Cnb = 0.0943
  Clp = -0.7289  Cnp = -0.0519  Clr = 0.2041  Cnr = -0.1350  CYp = -0.5441  CYr = 0.3640
  Cndr = 0.0653  Cldr = -0.0131  CYdr = -0.1305  Clda = 0.0000  Cnda = 0.0000
  spiral criterion Clb*Cnr - Cnb*Clr = 0.01749 (positive = stable)
glide trim against elevator (throttle 0):
  elev_deg    V     alpha   CL      L/D    sink    dV/delev
   -1.00   6.555    1.55  0.5426   6.570  0.9864   -0.740
   -2.00   7.528   -0.22  0.4105   5.952  1.2472   -1.149
   -3.00   9.217   -2.08  0.2717   4.766  1.8927   -2.141
   -4.00  13.374   -4.05  0.1236   2.693  4.6555   -6.239
   -5.00  21.565   -6.13  -0.0334  -0.874  16.2358  +15.212
   -6.00  11.311   -8.06  -0.1779  -3.688  2.9604   +5.278
   -7.00   8.333  -10.14  -0.3345  -5.671  1.4471   +2.159
   -8.00   6.813  -12.37  -0.5028  -6.858  0.9831   +1.243
   -9.00   5.842  -14.78  -0.6849  -7.366  0.7859   +0.844
  -10.00   5.139  -17.41  -0.8851  -7.374  0.6905   +0.634
  -11.00   4.923  -18.82  -0.9630  -6.898  0.7064   -0.021
  -12.00   4.957  -19.25  -0.9480  -6.287  0.7787   -0.068
  -13.00   5.025  -19.50  -0.9204  -5.747  0.8614   -0.068
  -14.00   5.092  -19.77  -0.8936  -5.231  0.9561   -0.067
  -15.00   5.158  -20.03  -0.8676  -4.745  1.0636   -0.065
  -16.00   5.222  -20.30  -0.8425  -4.292  1.1850   -0.063
  -17.00   5.283  -20.58  -0.8183  -3.872  1.3209   -0.060
  -18.00   5.340  -20.87  -0.7951  -3.488  1.4717   -0.056
  -19.00   5.392  -21.16  -0.7729  -3.138  1.6375   -0.050
  -20.00   5.438  -21.46  -0.7517  -2.820  1.8174   -0.043
  -21.00   5.452  -21.83  -0.7405  -2.596  1.9600   -0.004
  -22.00   5.451  -22.24  -0.7330  -2.405  2.0930   +0.004
  -23.00   5.361  -23.01  -0.7543  -2.333  2.1123   +0.091
  -24.00   5.274  -23.79  -0.7761  -2.268  2.1275   +0.086
  -25.00   5.191  -24.57  -0.7973  -2.206  2.1430   +0.081
   +0.00   5.905    3.26  0.6694   6.830  0.8554   +0.000
   +0.50   5.651    4.09  0.7310   6.872  0.8137   -0.489
   +1.00   5.431    4.91  0.7914   6.873  0.7819   -0.426
   +1.50   5.237    5.71  0.8509   6.843  0.7573   -0.375
   +2.00   5.070    6.49  0.9080   6.790  0.7387   -0.318
   +2.50   5.102    6.66  0.8965   6.739  0.7488   +0.064
   +3.00   5.145    6.78  0.8812   6.685  0.7612   +0.108
   +3.50   5.201    6.88  0.8623   6.628  0.7759   +0.112
   +4.00   5.258    6.97  0.8435   6.563  0.7920   +0.115
   +4.50   5.317    7.06  0.8248   6.490  0.8096   +0.118
   +5.00   5.377    7.16  0.8060   6.410  0.8289   +0.122
   +6.00   5.504    7.36  0.7687   6.224  0.8731   +0.130
   +7.00   5.639    7.55  0.7316   6.006  0.9262   +0.139
   +8.00   5.784    7.76  0.6947   5.755  0.9902   +0.148
   +9.00   5.939    7.97  0.6580   5.473  1.0673   +0.159
  +10.00   6.104    8.18  0.6215   5.163  1.1607   +0.170
  +11.00   6.282    8.40  0.5852   4.829  1.2739   +0.183
  +12.00   6.474    8.62  0.5493   4.475  1.4119   +0.197
  +13.00   6.680    8.85  0.5136   4.106  1.5806   +0.212
  +14.00   6.902    9.08  0.4782   3.730  1.7875   +0.228
  +15.00   7.141    9.32  0.4432   3.351  2.0420   +0.246
  +16.00   7.360    9.62  0.4131   3.000  2.3272   +0.137
  +17.00   7.325   10.20  0.4141   2.810  2.4559   -0.257
  +18.00   7.086   11.01  0.4416   2.752  2.4198   -0.230
  +19.00   6.870   11.81  0.4685   2.690  2.3935   -0.207
  +20.00   6.675   12.61  0.4948   2.627  2.3748   -0.188
  +21.00   6.498   13.40  0.5205   2.563  2.3620   -0.171
  +22.00   6.336   14.19  0.5456   2.499  2.3541   -0.157
  +23.00   6.187   14.97  0.5701   2.435  2.3500   -0.144
  +24.00   6.050   15.75  0.5939   2.373  2.3490   -0.133
  +25.00   5.923   16.52  0.6171   2.313  2.3506   -0.123
  best glide 6.877 at 5.537 m/s; minimum sink 0.6747 m/s at 4.912 m/s; slowest attached trim 4.912 m/s at elevator -10.50 deg
level flight: V, alpha, elevator, throttle, thrust, electrical power (incl. avionics), T*V/(P - avionics)
  V= 5.160 ok=1 alpha=  6.00 elev= +1.68 thr=0.2550 T=0.1153 N  P=2.824 W  eta=0.404
  V= 5.800 ok=1 alpha=  3.60 elev= +0.21 thr=0.2771 T=0.1151 N  P=2.955 W  eta=0.416
  V= 6.400 ok=1 alpha=  1.96 elev= -0.76 thr=0.3118 T=0.1187 N  P=3.144 W  eta=0.424
  V= 6.440 ok=1 alpha=  1.87 elev= -0.82 thr=0.3146 T=0.1191 N  P=3.158 W  eta=0.424
  V= 7.080 ok=1 alpha=  0.57 elev= -1.56 thr=0.3693 T=0.1261 N  P=3.428 W  eta=0.430
  V= 7.720 ok=1 alpha= -0.41 elev= -2.10 thr=0.4449 T=0.1355 N  P=3.762 W  eta=0.434
  V= 8.360 ok=1 alpha= -1.18 elev= -2.52 thr=0.5484 T=0.1468 N  P=4.161 W  eta=0.437
  V= 9.000 ok=1 alpha= -1.79 elev= -2.85 thr=0.6920 T=0.1597 N  P=4.625 W  eta=0.439
  V= 9.640 ok=1 alpha= -2.29 elev= -3.11 thr=0.8975 T=0.1740 N  P=5.156 W  eta=0.441
  V=10.280 ok=0 alpha= -1.25 elev= -2.33 thr=1.0500 T=0.1569 N  P=4.953 W  eta=0.448
climb with neutral elevator: throttle, V, climb rate, pitch, power
  thr=0.0  V= 5.905  climb=-0.855 m/s  pitch= -5.07 deg  alpha= 3.26  P=1.35 W
  thr=0.1  V= 5.914  climb=-0.555 m/s  pitch= -2.13 deg  alpha= 3.26  P=1.88 W
  thr=0.2  V= 5.916  climb=-0.252 m/s  pitch= +0.81 deg  alpha= 3.26  P=2.47 W
  thr=0.3  V= 5.910  climb=+0.054 m/s  pitch= +3.78 deg  alpha= 3.26  P=3.10 W
  thr=0.4  V= 5.896  climb=+0.363 m/s  pitch= +6.79 deg  alpha= 3.26  P=3.77 W
  thr=0.5  V= 5.872  climb=+0.675 m/s  pitch= +9.86 deg  alpha= 3.26  P=4.49 W
  thr=0.6  V= 5.839  climb=+0.989 m/s  pitch=+13.02 deg  alpha= 3.26  P=5.25 W
  thr=0.7  V= 5.795  climb=+1.307 m/s  pitch=+16.29 deg  alpha= 3.26  P=6.05 W
  thr=0.8  V= 5.738  climb=+1.626 m/s  pitch=+19.73 deg  alpha= 3.26  P=6.89 W
  thr=0.9  V= 5.666  climb=+1.948 m/s  pitch=+23.38 deg  alpha= 3.27  P=7.78 W
  thr=1.0  V= 5.573  climb=+2.272 m/s  pitch=+27.33 deg  alpha= 3.27  P=8.73 W
  60 s simulation at full throttle: V = 5.573, climb = 2.272 m/s

================ EasyStar 3 ================
W = 7.4556 N, S = 0.28003 m2, W/S = 26.62 N/m2, AR = 6.663
neutral glide (static solve, ok=1): V = 8.1613 m/s, alpha_body = 1.811 deg, CL = 0.6492, CD = 0.0663, L/D = 9.792, sink = 0.8292 m/s, Re_wing = 113233
neutral glide (120 s simulation, dt 1 ms): V = 8.1613 m/s, sink = 0.8292 m/s, glide ratio = 9.792
derivatives at the neutral trim (per rad; rates per pb/2V, qc/2V, rb/2V):
  CLa = 5.1358  Cma = -0.5833  static margin -dCm/dCL = 0.1136 c  -> neutral point 0.2111 c behind the wing quarter chord, CG 0.0976 c behind it
  Cmq = -9.953  CLq = 2.404  Cmde = 0.9926 /rad (0.01732 /deg)  CLde = -0.3702
  CYb = -0.2915  Clb = -0.1569  Cnb = 0.0717
  Clp = -0.8098  Cnp = -0.0723  Clr = 0.1934  Cnr = -0.0784  CYp = -0.3139  CYr = 0.2412
  Cndr = 0.0470  Cldr = -0.0043  CYdr = -0.1168  Clda = 0.3172  Cnda = -0.0117
  spiral criterion Clb*Cnr - Cnb*Clr = -0.00156 (positive = stable)
glide trim against elevator (throttle 0):
  elev_deg    V     alpha   CL      L/D    sink    dV/delev
   -1.00   9.322    0.04  0.4972   9.026  1.0265   -1.373
   -2.00  11.351   -1.85  0.3343   7.364  1.5273   -2.576
   -3.00  16.425   -3.90  0.1568   4.241  3.7698   -7.690
   -4.00  29.488   -6.15  -0.0391  -1.256  18.3663  +33.079
   -5.00  13.530   -8.40  -0.2341  -5.906  2.2588   +6.952
   -6.00   9.700  -10.98  -0.4592  -9.011  1.0699   +2.766
   -7.00   7.721  -14.03  -0.7258  -10.371  0.7410   +1.650
   -8.00   6.372  -17.90  -1.0655  -10.213  0.6209   +1.184
   -9.00   6.456  -18.20  -1.0369  -9.273  0.6922   -0.099
  -10.00   6.556  -18.43  -1.0042  -8.401  0.7749   -0.101
  -11.00   6.658  -18.67  -0.9722  -7.581  0.8706   -0.102
  -12.00   6.760  -18.91  -0.9410  -6.820  0.9808   -0.103
  -13.00   6.864  -19.16  -0.9106  -6.118  1.1071   -0.103
  -14.00   6.967  -19.41  -0.8810  -5.478  1.2510   -0.103
  -15.00   7.069  -19.67  -0.8522  -4.898  1.4142   -0.102
  -16.00   7.170  -19.92  -0.8243  -4.374  1.5979   -0.100
  -17.00   7.267  -20.19  -0.7973  -3.904  1.8032   -0.096
  -18.00   7.360  -20.46  -0.7713  -3.483  2.0310   -0.091
  -19.00   7.447  -20.73  -0.7462  -3.108  2.2810   -0.084
  -20.00   7.504  -21.04  -0.7271  -2.804  2.5207   -0.018
  -21.00   7.364  -21.85  -0.7521  -2.715  2.5455   +0.136
  -22.00   7.234  -22.65  -0.7765  -2.630  2.5709   +0.128
  -23.00   7.111  -23.44  -0.8003  -2.549  2.5969   +0.120
  -24.00   6.995  -24.24  -0.8235  -2.472  2.6232   +0.113
  -25.00   6.886  -25.03  -0.8461  -2.399  2.6498   +0.107
   +0.00   8.161    1.81  0.6492   9.792  0.8292   +0.000
   +0.50   7.740    2.66  0.7219   9.962  0.7731   -0.803
   +1.00   7.387    3.48  0.7927  10.036  0.7324   -0.677
   +1.50   7.085    4.29  0.8616  10.040  0.7023   -0.581
   +2.00   6.824    5.08  0.9289   9.992  0.6796   -0.505
   +2.50   6.594    5.84  0.9946   9.906  0.6623   -0.445
   +3.00   6.649    5.98  0.9782   9.831  0.6729   +0.146
   +3.50   6.723    6.07  0.9566   9.745  0.6863   +0.150
   +4.00   6.800    6.16  0.9349   9.647  0.7012   +0.155
   +4.50   6.880    6.25  0.9133   9.536  0.7176   +0.161
   +5.00   6.962    6.35  0.8917   9.410  0.7357   +0.166
   +6.00   7.136    6.54  0.8486   9.118  0.7780   +0.178
   +7.00   7.322    6.73  0.8055   8.769  0.8296   +0.192
   +8.00   7.523    6.93  0.7626   8.365  0.8930   +0.207
   +9.00   7.740    7.13  0.7198   7.910  0.9709   +0.224
  +10.00   7.976    7.34  0.6771   7.408  1.0670   +0.243
  +11.00   8.233    7.56  0.6346   6.867  1.1864   +0.265
  +12.00   8.514    7.77  0.5922   6.297  1.3354   +0.291
  +13.00   8.823    8.00  0.5500   5.707  1.5228   +0.320
  +14.00   9.164    8.22  0.5080   5.110  1.7601   +0.354
  +15.00   9.541    8.46  0.4662   4.515  2.0632   +0.393
  +16.00   9.961    8.70  0.4246   3.934  2.4539   +0.437
  +17.00  10.277    9.05  0.3953   3.456  2.8566   -0.083
  +18.00   9.915    9.84  0.4239   3.375  2.8171   -0.347
  +19.00   9.591   10.63  0.4521   3.288  2.7906   -0.311
  +20.00   9.300   11.41  0.4797   3.200  2.7739   -0.281
  +21.00   9.036   12.19  0.5069   3.111  2.7651   -0.255
  +22.00   8.795   12.96  0.5335   3.023  2.7624   -0.232
  +23.00   8.575   13.74  0.5596   2.936  2.7645   -0.213
  +24.00   8.373   14.50  0.5851   2.852  2.7705   -0.196
  +25.00   8.186   15.27  0.6101   2.770  2.7797   -0.181
  best glide 10.046 at 7.231 m/s; minimum sink 0.6209 m/s at 6.372 m/s; slowest attached trim 6.372 m/s at elevator -8.00 deg
level flight: V, alpha, elevator, throttle, thrust, electrical power (incl. avionics), T*V/(P - avionics)
  V= 6.960 ok=1 alpha=  4.62 elev= +1.71 thr=0.1354 T=0.7403 N  P=11.721 W  eta=0.497
  V= 7.800 ok=1 alpha=  2.53 elev= +0.43 thr=0.1447 T=0.7472 N  P=12.733 W  eta=0.512
  V= 8.400 ok=1 alpha=  1.41 elev= -0.23 thr=0.1555 T=0.7691 N  P=13.784 W  eta=0.520
  V= 8.640 ok=1 alpha=  1.02 elev= -0.45 thr=0.1608 T=0.7810 N  P=14.276 W  eta=0.522
  V= 9.480 ok=1 alpha= -0.11 elev= -1.08 thr=0.1834 T=0.8348 N  P=16.312 W  eta=0.529
  V=10.320 ok=1 alpha= -0.98 elev= -1.55 thr=0.2130 T=0.9045 N  P=18.835 W  eta=0.534
  V=11.160 ok=1 alpha= -1.66 elev= -1.90 thr=0.2504 T=0.9871 N  P=21.848 W  eta=0.537
  V=12.000 ok=1 alpha= -2.20 elev= -2.18 thr=0.2972 T=1.0809 N  P=25.364 W  eta=0.540
  V=12.840 ok=1 alpha= -2.64 elev= -2.40 thr=0.3556 T=1.1846 N  P=29.400 W  eta=0.542
  V=13.680 ok=1 alpha= -3.00 elev= -2.57 thr=0.4288 T=1.2972 N  P=33.976 W  eta=0.544
climb with neutral elevator: throttle, V, climb rate, pitch, power
  thr=0.0  V= 8.161  climb=-0.829 m/s  pitch= -4.02 deg  alpha= 1.81  P=1.35 W
  thr=0.1  V= 8.171  climb=-0.281 m/s  pitch= -0.16 deg  alpha= 1.81  P=8.96 W
  thr=0.2  V= 8.163  climb=+0.272 m/s  pitch= +3.72 deg  alpha= 1.81  P=17.85 W
  thr=0.3  V= 8.135  climb=+0.828 m/s  pitch= +7.65 deg  alpha= 1.81  P=27.82 W
  thr=0.4  V= 8.086  climb=+1.386 m/s  pitch=+11.68 deg  alpha= 1.81  P=38.73 W
  thr=0.5  V= 8.013  climb=+1.944 m/s  pitch=+15.86 deg  alpha= 1.81  P=50.55 W
  thr=0.6  V= 7.913  climb=+2.500 m/s  pitch=+20.23 deg  alpha= 1.82  P=63.25 W
  thr=0.7  V= 7.778  climb=+3.050 m/s  pitch=+24.91 deg  alpha= 1.82  P=76.89 W
  thr=0.8  V= 7.599  climb=+3.589 m/s  pitch=+30.01 deg  alpha= 1.82  P=91.55 W
  thr=0.9  V= 7.352  climb=+4.106 m/s  pitch=+35.78 deg  alpha= 1.83  P=107.41 W
  thr=1.0  V= 6.992  climb=+4.578 m/s  pitch=+42.73 deg  alpha= 1.83  P=124.89 W
  60 s simulation at full throttle: V = 15.391, climb = 2.536 m/s
```

### 6.3 p03_fullthrottle: hands-off full-throttle time history

Shows that the EasyStar's steady hands-off climb diverges in roll after the 40 s at which `aircraft_test` samples it, at two step sizes; and the same with lattice-level downwash, where the divergence comes before 40 s.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p03_fullthrottle.c -lm -o p03_fullthrottle && ./p03_fullthrottle > p03_fullthrottle.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p03_fullthrottle.c -lm -o p03_fullthrottle_var
KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007 ./p03_fullthrottle_var | head -22 > p03_fullthrottle_downwash.out
```

```
EasyStar 3, dt = 0.002
  t      V    climb   pitch   bank    yaw
  0.0   8.00  -0.00    0.00    0.00     0.00
  5.0   6.03   5.22   61.25   -0.00    -0.00
 10.0   7.46   3.96   33.88   -0.00    -0.00
 15.0   6.67   4.71   46.78   -0.00    -0.00
 20.0   7.17   4.54   40.96   -0.00    -0.00
 25.0   6.90   4.58   43.49   -0.00    -0.00
 30.0   7.04   4.58   42.43   -0.00    -0.00
 35.0   6.97   4.57   42.85   -0.00    -0.00
 40.0   7.00   4.58   42.69   -0.00    -0.00
 45.0   6.99   4.58   42.75   -0.06    -0.10
 50.0   7.00   4.58   42.67   -2.64    -4.25
 55.0  10.95   0.93    5.58  -48.54  -108.39
 60.0  15.05   1.56    5.64  -55.32    41.72
 65.0  16.10   1.35    4.21  -52.93   174.01
 70.0  16.48   0.73    1.83  -52.21   -55.39
 75.0  16.53   0.33    0.44  -52.65    75.25
 80.0  16.47   0.24    0.14  -53.20  -154.05
 85.0  16.41   0.29    0.35  -53.45   -23.37
 90.0  16.39   0.35    0.58  -53.47   107.27
EasyStar 3, dt = 0.001
  t      V    climb   pitch   bank    yaw
  0.0   8.00  -0.00    0.00    0.00     0.00
  5.0   6.03   5.22   61.25   -0.00    -0.00
 10.0   7.46   3.96   33.88   -0.00    -0.00
 15.0   6.67   4.71   46.78   -0.00    -0.00
 20.0   7.17   4.54   40.96   -0.00    -0.00
 25.0   6.90   4.58   43.49   -0.00    -0.00
 30.0   7.04   4.58   42.43   -0.00    -0.00
 35.0   6.97   4.57   42.85   -0.00    -0.00
 40.0   7.00   4.58   42.69   -0.00    -0.00
 45.0   6.99   4.58   42.75   -0.03    -0.04
 50.0   6.99   4.58   42.72   -1.14    -1.83
 55.0   8.24   3.46   27.42  -36.91   -66.08
 60.0  15.39   2.54    8.84  -49.27    90.93
 65.0  16.65   0.86    2.12  -50.44  -135.54
 70.0  16.69   0.10   -0.44  -52.09    -4.45
 75.0  16.51   0.05   -0.53  -53.30   126.43
 80.0  16.39   0.23    0.14  -53.68  -102.83
 85.0  16.36   0.36    0.63  -53.60    27.81
 90.0  16.38   0.41    0.78  -53.43   158.42
50 cm, dt = 0.002
  t      V    climb   pitch   bank    yaw
  0.0   6.00  -0.00    0.00    0.00     0.00
  5.0   5.54   1.93   23.93   -0.00    -0.00
 10.0   5.56   2.22   26.88   -0.00    -0.00
 15.0   5.57   2.26   27.27   -0.00    -0.00
 20.0   5.57   2.27   27.32   -0.00    -0.00
 25.0   5.57   2.27   27.32   -0.00    -0.00
 30.0   5.57   2.27   27.33   -0.00    -0.00
 35.0   5.57   2.27   27.33   -0.00    -0.00
 40.0   5.57   2.27   27.33   -0.00    -0.00
 45.0   5.57   2.27   27.33   -0.00    -0.00
 50.0   5.57   2.27   27.33   -0.00    -0.00
 55.0   5.57   2.27   27.33   -0.00    -0.00
 60.0   5.57   2.27   27.33   -0.00    -0.00
 65.0   5.57   2.27   27.33   -0.00    -0.00
 70.0   5.57   2.27   27.33   -0.00    -0.00
 75.0   5.57   2.27   27.33   -0.01    -0.02
 80.0   5.57   2.27   27.33   -0.04    -0.16
 85.0   5.57   2.27   27.32   -0.28    -1.19
 90.0   5.58   2.27   27.27   -2.10    -8.81
```

```
## KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007
EasyStar 3, dt = 0.002
  t      V    climb   pitch   bank    yaw
  0.0   8.00  -0.00    0.00    0.00     0.00
  5.0   4.93   4.59   70.01   -0.00    -0.00
 10.0  10.87   6.32   34.97   -0.00    -0.00
 15.0   4.55   2.47   43.21   -0.00    -0.00
 20.0   6.30   5.50   61.72   -0.01    -0.02
 25.0   7.96   3.84   30.22   -0.71    -1.30
 30.0   6.61   4.07   42.03  -29.51   -45.45
 35.0  15.01   3.01   11.56  -54.27    88.34
 40.0  16.21   1.69    5.87  -56.92   174.88
 45.0  16.38   1.02    3.45  -57.58  -104.14
 50.0  16.43   0.65    2.13  -57.97   -23.68
 55.0  16.45   0.44    1.39  -58.23    56.69
 60.0  16.45   0.32    0.98  -58.40   137.03
 65.0  16.45   0.25    0.75  -58.52  -142.64
 70.0  16.45   0.21    0.62  -58.59   -62.32
 75.0  16.45   0.19    0.55  -58.63    17.99
 80.0  16.45   0.18    0.51  -58.66    98.31
 85.0  16.45   0.17    0.49  -58.68   178.62
 90.0  16.45   0.17    0.48  -58.69  -101.07
EasyStar 3, dt = 0.001
```

### 6.4 p04_wingonly and vlm.py: the strip wing against a vortex lattice

`p04_wingonly` zeroes tail areas and body drag and prints wing-alone derivatives of the code (also to `wingonly.csv`, which `vlm.py` reads). `vlm.py`: horseshoe lattice, 4 chordwise × 48 spanwise, same planform and dihedral break, flat wake along the free stream, forces by Kutta-Joukowski on bound segments and on the chordwise legs (the legs carry the sideslip loading of a flat wing; without them the dihedral effect comes out half as large). Validation block first. One downwash row (50 cm, tail 0.15 c above the wing plane) is invalid: the sample points sit on wake lines.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p04_wingonly.c -lm -o p04_wingonly && ./p04_wingonly > p04_wingonly.out
python3 vlm.py > vlm.out            # 4 s
python3 gmatrix.py > gmatrix.out    # writes gmatrix.h: 12x12 strip influence matrices from the same lattice
```

```
50cm at V = 5.9048, alpha_body = 3.2590 deg
             wing only  aircraft
  CL            0.6855    0.6694
  CD            0.0862    0.0980
  Cm           -0.0365   -0.0000
  CLa           4.1818    4.5607
  Cma           0.1728   -0.7153
  Cmq           0.0027   -9.9949
  CYb          -0.1973   -0.4382
  Clb          -0.2480   -0.2721
  Cnb          -0.0261    0.0943
  Clp          -0.7241   -0.7289
  Cnp          -0.0760   -0.0519
  Clr           0.1800    0.2041
  Cnr          -0.0146   -0.1350
  Clda          0.0000    0.0000
  Cnda          0.0000    0.0000
  Cmde          0.0000    1.1871
  Cndr          0.0000    0.0653
easystar at V = 8.1613, alpha_body = 1.8109 deg
             wing only  aircraft
  CL            0.6539    0.6492
  CD            0.0609    0.0663
  Cm           -0.0124   -0.0000
  CLa           4.7732    5.1358
  Cma           0.4036   -0.5833
  Cmq          -0.0683   -9.9531
  CYb          -0.0774   -0.2915
  Clb          -0.1491   -0.1569
  Cnb          -0.0146    0.0717
  Clp          -0.8092   -0.8098
  Cnp          -0.0786   -0.0723
  Clr           0.1871    0.1934
  Cnr          -0.0090   -0.0784
  Clda          0.3172    0.3172
  Cnda         -0.0117   -0.0117
  Cmde          0.0000    0.9926
  Cndr          0.0000    0.0470
```

```
=== validation of the lattice against known results ===
   flat wing in sideslip, Clb/CL per rad: bound segments only +0.0417, with chordwise legs -0.1501; -0.75/AR = -0.1875
flat rectangular wing AR 4: CLa = 3.662 (Helmbold 3.883), e = 1.014, Clp = -0.348, strip value -a/6 with a = 2pi/(1+2/AR): -0.698
   flat wing in sideslip, Clb/CL per rad: bound segments only +0.0413, with chordwise legs -0.0855; -0.75/AR = -0.1250
flat rectangular wing AR 6: CLa = 4.269 (Helmbold 4.529), e = 1.004, Clp = -0.456, strip value -a/6 with a = 2pi/(1+2/AR): -0.785
   flat wing in sideslip, Clb/CL per rad: bound segments only +0.0392, with chordwise legs -0.0555; -0.75/AR = -0.0938
flat rectangular wing AR 8: CLa = 4.643 (Helmbold 4.906), e = 0.992, Clp = -0.535, strip value -a/6 with a = 2pi/(1+2/AR): -0.838

=== 50cm: wing alone, lattice 4 chordwise x 48 spanwise, V = 5.905 m/s, alpha_body = 3.259 deg ===
AR (developed) = 4.545
lift slope per rad: lattice 3.8429 | code section formula 2pi/(1+2/AR) = 4.3633 | code wing-only CLa (probe) 4.1818 | Helmbold 4.0999
  code / lattice = 1.088
lattice at this alpha: CL = 0.6227 (code wing-only 0.6855), induced CD = 0.02737, span efficiency e = 0.992 (code uses 0.85 including viscous part)
span loading cl_local/CL_wing by model panel (root -> tip), lattice; the code has 1.000 on all six (times cos(dihedral)):
  1.215  1.188  1.149  1.024  0.867  0.556
  root panel / tip panel = 2.18; the lattice wing reaches a section cl of 1.0x at the root when CL_wing = 0.823 x that value
  derivative (wing alone, per rad)             lattice      code  code/lattice
  Clb (dihedral effect)                        -0.2101   -0.2480          1.18
  Clp (roll damping)                           -0.3758   -0.7241          1.93
  Clr (roll due to yaw rate)                    0.1624    0.1800          1.11
  Cnp (yaw due to roll rate)                   -0.0679   -0.0760          1.12
  Cnr wing (lattice: induced part only)        -0.0058   -0.0146          2.52
  Cnb wing                                     -0.0205   -0.0261          1.27
  CYb wing                                     -0.0766   -0.1973          2.57
downwash of the wing at the tail quarter chord (x = -0.25 m), mean over the tail span 0.224 m (45% of the wing span):
  tail -0.30 c above the wing plane: d(eps)/d(alpha) = 0.543   eps at trim = 4.75 deg
  tail -0.15 c above the wing plane: d(eps)/d(alpha) = 5.079   eps at trim = 6.87 deg
  tail +0.00 c in    the wing plane: d(eps)/d(alpha) = 0.421   eps at trim = 4.50 deg
  tail +0.15 c below the wing plane: d(eps)/d(alpha) = 0.387   eps at trim = 4.16 deg
  tail +0.30 c below the wing plane: d(eps)/d(alpha) = 0.354   eps at trim = 3.83 deg
  code: eps = 2 CL/(pi AR) -> d(eps)/d(alpha) = 2 CLa_wing/(pi AR) = 0.586, eps at trim = 5.50 deg
wing + tail lattice (tail +0.00 c): CLa = 4.3963, static margin = 0.2154 c (code: 0.1568 c), neutral point 0.2699 c behind the wing quarter chord
wing + tail lattice (tail +0.15 c): CLa = 4.4260, static margin = 0.2279 c (code: 0.1568 c), neutral point 0.2824 c behind the wing quarter chord
tail alone (AR 4): lattice slope 3.765 /rad, code 4.189 /rad, ratio code/lattice 1.113

=== easystar: wing alone, lattice 4 chordwise x 48 spanwise, V = 8.161 m/s, alpha_body = 1.811 deg ===
AR (developed) = 6.663
lift slope per rad: lattice 4.4107 | code section formula 2pi/(1+2/AR) = 4.8327 | code wing-only CLa (probe) 4.7732 | Helmbold 4.6742
  code / lattice = 1.082
lattice at this alpha: CL = 0.6031 (code wing-only 0.6539), induced CD = 0.01745, span efficiency e = 0.996 (code uses 0.85 including viscous part)
span loading cl_local/CL_wing by model panel (root -> tip), lattice; the code has 1.000 on all six (times cos(dihedral)):
  1.171  1.151  1.117  1.042  0.912  0.607
  root panel / tip panel = 1.93; the lattice wing reaches a section cl of 1.0x at the root when CL_wing = 0.854 x that value
  derivative (wing alone, per rad)             lattice      code  code/lattice
  Clb (dihedral effect)                        -0.1375   -0.1491          1.08
  Clp (roll damping)                           -0.4848   -0.8092          1.67
  Clr (roll due to yaw rate)                    0.1505    0.1871          1.24
  Cnp (yaw due to roll rate)                   -0.0589   -0.0786          1.33
  Cnr wing (lattice: induced part only)        -0.0038   -0.0090          2.34
  Cnb wing                                     -0.0109   -0.0146          1.33
  CYb wing                                     -0.0281   -0.0774          2.75
  Clda (aileron, same 0.35 angle shift)         0.1918    0.3172          1.65
  Cnda (adverse yaw)                           -0.0117   -0.0117          1.00
downwash of the wing at the tail quarter chord (x = -0.55 m), mean over the tail span 0.424 m (31% of the wing span):
  tail -0.30 c above the wing plane: d(eps)/d(alpha) = 0.402   eps at trim = 3.04 deg
  tail -0.15 c above the wing plane: d(eps)/d(alpha) = 0.269   eps at trim = 3.01 deg
  tail +0.00 c in    the wing plane: d(eps)/d(alpha) = 0.360   eps at trim = 3.01 deg
  tail +0.15 c below the wing plane: d(eps)/d(alpha) = 0.344   eps at trim = 2.90 deg
  tail +0.30 c below the wing plane: d(eps)/d(alpha) = 0.328   eps at trim = 2.78 deg
  code: eps = 2 CL/(pi AR) -> d(eps)/d(alpha) = 2 CLa_wing/(pi AR) = 0.456, eps at trim = 3.58 deg
wing + tail lattice (tail +0.00 c): CLa = 4.8366, static margin = 0.1310 c (code: 0.1136 c), neutral point 0.2286 c behind the wing quarter chord
wing + tail lattice (tail +0.15 c): CLa = 4.8480, static margin = 0.1365 c (code: 0.1136 c), neutral point 0.2341 c behind the wing quarter chord
tail alone (AR 4): lattice slope 3.765 /rad, code 4.189 /rad, ratio code/lattice 1.113
```

```
50cm row sums (cl per rad of uniform alpha), left root->tip then right root->tip:
   [4.621 4.541 4.368 4.048 3.465 2.229 4.621 4.541 4.368 4.048 3.465 2.229]  mean 3.8784  code strip slope 4.3633
   diagonal: [1.399 1.394 1.386 1.36  1.286 0.971 1.399 1.394 1.386 1.36  1.286 0.971]
   response to antisymmetric unit alpha (right panels): [1.286 2.476 2.971 3.075 2.806 1.877]
easystar row sums (cl per rad of uniform alpha), left root->tip then right root->tip:
   [5.136 5.067 4.914 4.623 4.057 2.701 5.136 5.067 4.914 4.623 4.057 2.701]  mean 4.4162  code strip slope 4.8327
   diagonal: [1.798 1.794 1.787 1.768 1.704 1.344 1.798 1.794 1.787 1.768 1.704 1.344]
   response to antisymmetric unit alpha (right panels): [1.706 3.15  3.694 3.804 3.51  2.406]
```

### 6.5 p05_controls and p06_rollstep: control power against deflection

`p05`: static rolling moment against aileron at three speeds (EasyStar), pitching moment against elevator, yawing moment against rudder at 0 and 10° of sideslip. `p06`: simulated aileron step from trimmed level flight, bank after 0.25, 0.5 and 1 s. The `_var` runs repeat them with the lift limit moved by 60% of the flap's lift increment (`KN_FLAP_CLMAX=0.6`), with a 12° stall blend (`KN_STALL_WIDTH_DEG=12`), and both. In `p05_controls_var.out` only the static moments are used: the steady-roll-rate column there lands on a second root and is not relied on.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p05_controls.c -lm -o p05_controls && ./p05_controls > p05_controls.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p06_rollstep.c -lm -o p06_rollstep && ./p06_rollstep > p06_rollstep.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p06_rollstep.c -lm -o p06_rollstep_var
(KN_FLAP_CLMAX=0.6 ./p06_rollstep_var; KN_FLAP_CLMAX=0.6 KN_STALL_WIDTH_DEG=12 ./p06_rollstep_var; KN_STALL_WIDTH_DEG=12 ./p06_rollstep_var) > p06_rollstep_var.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p05_controls.c -lm -o p05_controls_var && KN_FLAP_CLMAX=0.6 ./p05_controls_var > p05_controls_var.out
```

```

EasyStar aileron at V = 8.4 m/s (level trim: alpha_body 1.41 deg, CL 0.616, elevator -0.23 deg, throttle 0.156)
  da_deg   stick    Cl        Cn      Cl/Cl_lin  p_ss deg/s  p_ss/da (1/s)
    0.0    0.00   0.00000  0.00000    1.000       -0.00     0.000
    2.0    0.08   0.01107 -0.00044    1.000        9.65     4.825
    4.0    0.16   0.02214 -0.00089    1.000       19.30     4.825
    6.0    0.24   0.03320 -0.00133    1.000       28.96     4.826
    7.0    0.28   0.03874 -0.00155    1.000       33.79     4.827
    8.0    0.32   0.04427 -0.00178    1.000       38.62     4.828
    9.0    0.36   0.04981 -0.00200    1.000       43.46     4.828
   10.0    0.40   0.05534 -0.00222    1.000       48.29     4.829
   11.0    0.44   0.06087 -0.00244    1.000       53.13     4.830
   12.0    0.48   0.06641 -0.00266    1.000       57.98     4.831
   13.0    0.52   0.06936 -0.00277    0.964       62.82     4.832
   14.0    0.56   0.06466 -0.00261    0.835       67.67     4.834
   16.0    0.64   0.05611 -0.00272    0.634       77.38     4.836
   18.0    0.72   0.04869 -0.00339    0.489       87.11     4.839
   20.0    0.80   0.04238 -0.00459    0.383       96.86     4.843
   22.0    0.88   0.04146 -0.00589    0.341      106.63     4.847
   24.0    0.96   0.04933 -0.00653    0.371      116.42     4.851
  static rolling moment peaks at 13.0 deg (Cl = 0.06936); steady roll rate peaks at 25.0 deg (121.3 deg/s)

EasyStar aileron at V = 7.0 m/s (level trim: alpha_body 4.51 deg, CL 0.887, elevator 1.64 deg, throttle 0.136)
  da_deg   stick    Cl        Cn      Cl/Cl_lin  p_ss deg/s  p_ss/da (1/s)
    0.0    0.00   0.00000 -0.00000    1.000        0.00     0.000
    2.0    0.08   0.01110 -0.00017    1.000        7.94     3.969
    4.0    0.16   0.02202 -0.00034    0.992       15.88     3.969
    6.0    0.24   0.01280 -0.00092    0.384       23.82     3.970
    7.0    0.28   0.00862 -0.00139    0.222       27.79     3.971
    8.0    0.32   0.00474 -0.00200    0.107       31.77     3.971
    9.0    0.36   0.00114 -0.00272    0.023       36.15     4.016
   10.0    0.40  -0.00218 -0.00356   -0.039      -18.56    -1.856
   11.0    0.44  -0.00521 -0.00452   -0.085      -14.78    -1.344
   12.0    0.48  -0.00796 -0.00560   -0.120      -11.01    -0.918
   13.0    0.52  -0.00759 -0.00636   -0.105       -7.24    -0.557
   14.0    0.56  -0.00363 -0.00663   -0.047       -3.47    -0.248
   16.0    0.64   0.00427 -0.00718    0.048       67.43     4.214
   18.0    0.72   0.01215 -0.00774    0.122       76.03     4.224
   20.0    0.80   0.02000 -0.00832    0.180       19.18     0.959
   22.0    0.88   0.02783 -0.00891    0.228       26.74     1.215
   24.0    0.96   0.03563 -0.00952    0.267       34.48     1.437
  static rolling moment peaks at 25.0 deg (Cl = 0.03952); steady roll rate peaks at 19.0 deg (80.3 deg/s)

EasyStar aileron at V = 12.0 m/s (level trim: alpha_body -2.20 deg, CL 0.302, elevator -2.18 deg, throttle 0.297)
  da_deg   stick    Cl        Cn      Cl/Cl_lin  p_ss deg/s  p_ss/da (1/s)
    0.0    0.00  -0.00000  0.00000    1.000       -0.00     0.000
    2.0    0.08   0.01103 -0.00076    1.000       13.92     6.962
    4.0    0.16   0.02206 -0.00152    1.000       27.85     6.962
    6.0    0.24   0.03309 -0.00227    1.000       41.78     6.964
    7.0    0.28   0.03860 -0.00265    1.000       48.75     6.965
    8.0    0.32   0.04412 -0.00303    1.000       55.72     6.966
    9.0    0.36   0.04963 -0.00341    1.000       62.70     6.967
   10.0    0.40   0.05514 -0.00379    1.000       69.68     6.968
   11.0    0.44   0.06066 -0.00417    1.000       76.66     6.969
   12.0    0.48   0.06617 -0.00455    1.000       83.65     6.971
   13.0    0.52   0.07169 -0.00493    1.000       90.64     6.972
   14.0    0.56   0.07720 -0.00530    1.000       97.64     6.974
   16.0    0.64   0.08823 -0.00606    1.000      111.65     6.978
   18.0    0.72   0.09926 -0.00682    1.000      125.69     6.983
   20.0    0.80   0.11029 -0.00758    1.000      139.75     6.988
   22.0    0.88   0.12132 -0.00834    1.000      153.85     6.993
   24.0    0.96   0.12171 -0.00800    0.920      167.99     6.999
  static rolling moment peaks at 23.0 deg (Cl = 0.12644); steady roll rate peaks at 25.0 deg (175.1 deg/s)

50 cm elevator at V = 6.4 m/s, alpha_body = 1.96 deg (level trim) and at two other alphas: Cm about the CG
  de_deg   Cm(trim alpha)  Cm(alpha+4)  Cm(alpha-4)   tail-lift-direction check: dCm/dde local (per deg, trim alpha)
    -25     -0.3760       -0.3032      -0.4550     +0.00000
    -24     -0.4057       -0.3215      -0.4343     -0.02974
    -23     -0.4392       -0.3435      -0.4137     -0.03346
    -22     -0.4418       -0.3692      -0.3930     -0.00269
    -21     -0.4210       -0.3988      -0.3724     +0.02086
    -20     -0.4001       -0.4323      -0.3517     +0.02086
    -19     -0.3793       -0.4302      -0.3310     +0.02085
    -18     -0.3584       -0.4093      -0.3103     +0.02085
    -17     -0.3376       -0.3883      -0.2897     +0.02084
    -16     -0.3167       -0.3673      -0.2690     +0.02084
    -15     -0.2959       -0.3464      -0.2483     +0.02083
    -14     -0.2751       -0.3255      -0.2276     +0.02082
    -13     -0.2543       -0.3046      -0.2068     +0.02082
    -12     -0.2335       -0.2837      -0.1861     +0.02081
    -11     -0.2127       -0.2629      -0.1654     +0.02081
    -10     -0.1918       -0.2420      -0.1447     +0.02080
     -5     -0.0879       -0.1381      -0.0410     +0.02077
     +0      0.0159       -0.0346       0.0629     +0.02074
     +5      0.1195        0.0685       0.1669     +0.02072
    +10      0.2230        0.1712       0.2711     +0.02069
    +11      0.2437        0.1917       0.2920     +0.02068
    +12      0.2643        0.2121       0.3128     +0.02068
    +13      0.2850        0.2326       0.3337     +0.02067
    +14      0.3057        0.2530       0.3545     +0.02067
    +15      0.3263        0.2734       0.3351     +0.02066
    +16      0.3470        0.2938       0.3028     +0.02065
    +17      0.3676        0.3142       0.2742     +0.02065
    +18      0.3437        0.3345       0.2492     -0.02397
    +19      0.3114        0.3549       0.2279     -0.03225
    +20      0.2827        0.3752       0.2169     -0.02870
    +21      0.2575        0.3468       0.2266     -0.02520
    +22      0.2358        0.3148       0.2363     -0.02175
    +23      0.2265        0.2861       0.2459     -0.00927
    +24      0.2359        0.2608       0.2553     +0.00937
    +25      0.2451        0.2387       0.2646     +0.00926

EasyStar elevator at V = 8.4 m/s, alpha_body = 1.41 deg (level trim) and at two other alphas: Cm about the CG
  de_deg   Cm(trim alpha)  Cm(alpha+4)  Cm(alpha-4)   tail-lift-direction check: dCm/dde local (per deg, trim alpha)
    -25     -0.2622       -0.2365      -0.3870     +0.00000
    -24     -0.2822       -0.2282      -0.3728     -0.02006
    -23     -0.3053       -0.2198      -0.3556     -0.02308
    -22     -0.3315       -0.2233      -0.3383     -0.02615
    -21     -0.3606       -0.2399      -0.3211     -0.02908
    -20     -0.3432       -0.2596      -0.3039     +0.01740
    -19     -0.3258       -0.2825      -0.2867     +0.01739
    -18     -0.3084       -0.3085      -0.2695     +0.01739
    -17     -0.2910       -0.3344      -0.2522     +0.01739
    -16     -0.2736       -0.3169      -0.2350     +0.01738
    -15     -0.2562       -0.2994      -0.2177     +0.01738
    -14     -0.2389       -0.2819      -0.2005     +0.01738
    -13     -0.2215       -0.2645      -0.1832     +0.01737
    -12     -0.2041       -0.2470      -0.1659     +0.01737
    -11     -0.1867       -0.2296      -0.1486     +0.01737
    -10     -0.1694       -0.2121      -0.1314     +0.01736
     -5     -0.0826       -0.1252      -0.0448     +0.01735
     +0      0.0041       -0.0385       0.0418     +0.01733
     +5      0.0906        0.0478       0.1287     +0.01731
    +10      0.1772        0.1338       0.2156     +0.01729
    +11      0.1944        0.1509       0.2331     +0.01729
    +12      0.2117        0.1681       0.2505     +0.01729
    +13      0.2290        0.1852       0.2679     +0.01728
    +14      0.2463        0.2023       0.2853     +0.01728
    +15      0.2636        0.2194       0.2957     +0.01728
    +16      0.2808        0.2365       0.2670     +0.01727
    +17      0.2981        0.2536       0.2414     +0.01727
    +18      0.3154        0.2707       0.2189     +0.01727
    +19      0.3225        0.2877       0.1994     +0.00714
    +20      0.2939        0.3048       0.1830     -0.02866
    +21      0.2682        0.3218       0.1842     -0.02565
    +22      0.2455        0.3388       0.1924     -0.02269
    +23      0.2258        0.3427       0.2004     -0.01976
    +24      0.2089        0.3143       0.2084     -0.01688
    +25      0.2112        0.2886       0.2163     +0.00232

50 cm rudder at V = 6.4 m/s: Cn at sideslip 0, +5, +10, -10 deg (positive sideslip = wind from the right)
  dr_deg   Cn(b=0)   Cn(b=5)   Cn(b=10)  Cn(b=-10)
    -25  -0.02854  -0.01948  -0.01065  -0.03143
    -20  -0.02283  -0.01387  -0.00508  -0.02835
    -15  -0.01712  -0.00824   0.00055  -0.02481
    -10  -0.01141  -0.00258   0.00624  -0.02910
     -5  -0.00571   0.00312   0.01199  -0.02369
     +0  -0.00000   0.00885   0.01781  -0.01781
     +5   0.00571   0.01460   0.02369  -0.01199
    +10   0.01141   0.02039   0.02910  -0.00624
    +15   0.01712   0.02622   0.02481  -0.00055
    +20   0.02283   0.02909   0.02835   0.00508
    +25   0.02854   0.02610   0.03143   0.01065

EasyStar rudder at V = 8.4 m/s: Cn at sideslip 0, +5, +10, -10 deg (positive sideslip = wind from the right)
  dr_deg   Cn(b=0)   Cn(b=5)   Cn(b=10)  Cn(b=-10)
    -25  -0.02053  -0.01397  -0.00759  -0.02269
    -20  -0.01642  -0.00994  -0.00358  -0.02047
    -15  -0.01232  -0.00589   0.00047  -0.01793
    -10  -0.00821  -0.00182   0.00456  -0.02101
     -5  -0.00411   0.00228   0.00870  -0.01711
     +0   0.00000   0.00640   0.01288  -0.01288
     +5   0.00411   0.01054   0.01711  -0.00870
    +10   0.00821   0.01471   0.02101  -0.00456
    +15   0.01232   0.01889   0.01793  -0.00047
    +20   0.01642   0.02097   0.02047   0.00358
    +25   0.02053   0.01881   0.02269   0.00759
```

```

V = 8.4 m/s (CL 0.616, 1.28 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       22.34         4.86        8.96       16.40      3.280
     10  0.40       44.70         9.73       17.97       33.26      3.326
     12  0.48       53.65        11.69       21.61       40.23      3.353
     14  0.56       62.60        13.62       25.26       47.36      3.383
     16  0.64       71.49        15.47       28.87       54.62      3.414
     19  0.76       84.32        17.94       34.15       65.78      3.462
     22  0.88       94.67        19.74       39.03       75.11      3.414
     25  1.00      100.14        21.39       43.91       85.11      3.405

V = 7.0 m/s (CL 0.887, 1.07 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       17.80         3.75        6.73       11.38      2.276
     10  0.40      -18.58        -4.56      -10.22        1.62      0.162
     12  0.48      -13.11        -3.27       -7.46        3.88      0.324
     14  0.56       -6.72        -1.82       -4.60        6.76      0.483
     16  0.64       -0.31        -0.40       -1.73       10.35      0.647
     19  0.76        9.31         1.73        2.62       17.42      0.917
     22  0.88       19.91         4.13        7.33       27.54      1.252
     25  1.00       31.70         6.86       12.66       41.69      1.668

V = 7.5 m/s (CL 0.773, 1.14 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       19.47         4.18        7.55       13.21      2.642
     10  0.40       38.82         8.25       15.08       26.77      2.677
     12  0.48       45.62         9.49       17.86       32.14      2.679
     14  0.56       42.78         9.58       19.90       36.97      2.641
     16  0.64        5.40         1.04       11.43       34.34      2.146
     19  0.76       15.87         3.35       15.21       43.12      2.269
     22  0.88       26.46         5.73       19.83       52.02      2.364
     25  1.00       37.05         8.12       24.97       61.03      2.441

V = 12.0 m/s (CL 0.302, 1.83 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       33.40         7.54       14.45       28.68      5.736
     10  0.40       66.84        15.09       29.03       58.24      5.824
     12  0.48       80.22        18.12       34.92       70.63      5.886
     14  0.56       93.63        21.14       40.86       83.51      5.965
     16  0.64      107.04        24.18       46.86       97.01      6.063
     19  0.76      127.20        28.74       55.97      118.54      6.239
     22  0.88      147.39        33.31       65.24      141.49      6.431
     25  1.00      167.65        37.88       74.68      165.26      6.611
```

With the three remedies, in the order of the command above:

```
## KN_FLAP_CLMAX=0.6

V = 8.4 m/s (CL 0.616, 1.28 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       22.34         4.86        8.96       16.40      3.280
     10  0.40       44.70         9.73       17.97       33.26      3.326
     12  0.48       53.65        11.69       21.61       40.23      3.353
     14  0.56       62.61        13.64       25.27       47.37      3.384
     16  0.64       71.58        15.60       28.95       54.71      3.419
     19  0.76       85.05        18.54       34.54       66.19      3.483
     22  0.88       98.55        21.49       40.21       75.44      3.429
     25  1.00      113.07        24.67       46.17       86.64      3.466

V = 7.0 m/s (CL 0.887, 1.07 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       17.85         3.79        6.76       11.41      2.281
     10  0.40       38.25        11.05       33.22       42.65      4.265
     12  0.48       51.92        16.48       38.05       49.72      4.143
     14  0.56       68.52        19.80       41.42       56.23      4.016
     16  0.64       84.84        22.38       44.53       62.09      3.881
     19  0.76      104.81        25.57       49.02       70.25      3.697
     22  0.88      120.62        28.32       53.38       79.66      3.621
     25  1.00      134.10        30.80       57.65       89.97      3.599

V = 7.5 m/s (CL 0.773, 1.14 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       19.47         4.18        7.55       13.21      2.642
     10  0.40       38.96         8.37       15.15       26.85      2.685
     12  0.48       46.76        10.04       18.21       32.51      2.709
     14  0.56       54.57        11.72       21.29       38.31      2.736
     16  0.64       63.24        13.75       24.74       43.22      2.701
     19  0.76       79.46        19.71       37.13       58.52      3.080
     22  0.88      100.41        25.89       48.35       76.86      3.494
     25  1.00      121.86        30.16       55.12       90.93      3.637

V = 12.0 m/s (CL 0.302, 1.83 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       33.40         7.54       14.45       28.68      5.736
     10  0.40       66.84        15.09       29.03       58.24      5.824
     12  0.48       80.22        18.12       34.92       70.63      5.886
     14  0.56       93.63        21.14       40.86       83.51      5.965
     16  0.64      107.04        24.18       46.86       97.01      6.063
     19  0.76      127.20        28.74       55.97      118.54      6.239
     22  0.88      147.39        33.31       65.24      141.49      6.431
     25  1.00      167.64        37.90       74.70      165.29      6.611

## KN_FLAP_CLMAX=0.6 KN_STALL_WIDTH_DEG=12

V = 8.4 m/s (CL 0.616, 1.28 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       22.34         4.86        8.96       16.40      3.280
     10  0.40       44.70         9.73       17.97       33.26      3.326
     12  0.48       53.65        11.69       21.61       40.23      3.353
     14  0.56       62.61        13.64       25.27       47.37      3.384
     16  0.64       71.58        15.60       28.95       54.71      3.419
     19  0.76       85.05        18.54       34.54       66.19      3.483
     22  0.88       98.55        21.49       40.21       77.10      3.505
     25  1.00      112.55        24.53       46.04       88.35      3.534

V = 7.0 m/s (CL 0.887, 1.07 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       17.85         3.79        6.76       11.41      2.281
     10  0.40       36.68         7.91       13.88       24.04      2.404
     12  0.48       45.74        10.11       17.56       30.18      2.515
     14  0.56       55.40        12.55       21.80       35.56      2.540
     16  0.64       65.41        15.10       26.34       40.27      2.517
     19  0.76       80.89        18.81       32.96       48.92      2.575
     22  0.88       96.33        22.36       39.30       58.68      2.667
     25  1.00      111.49        25.75       45.44       69.52      2.781

V = 7.5 m/s (CL 0.773, 1.14 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       19.47         4.18        7.55       13.21      2.642
     10  0.40       38.96         8.37       15.15       26.85      2.685
     12  0.48       46.76        10.04       18.21       32.51      2.709
     14  0.56       54.57        11.72       21.29       38.31      2.736
     16  0.64       62.76        13.51       24.49       43.77      2.736
     19  0.76       76.28        16.50       29.70       50.75      2.671
     22  0.88       91.11        19.99       35.64       59.75      2.716
     25  1.00      106.77        23.57       41.91       70.34      2.813

V = 12.0 m/s (CL 0.302, 1.83 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       33.40         7.54       14.45       28.68      5.736
     10  0.40       66.84        15.09       29.03       58.24      5.824
     12  0.48       80.22        18.12       34.92       70.63      5.886
     14  0.56       93.63        21.14       40.86       83.51      5.965
     16  0.64      107.04        24.18       46.86       97.01      6.063
     19  0.76      127.20        28.74       55.97      118.54      6.239
     22  0.88      147.39        33.31       65.24      141.49      6.431
     25  1.00      167.64        37.90       74.70      165.29      6.611

## KN_STALL_WIDTH_DEG=12 only

V = 8.4 m/s (CL 0.616, 1.28 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       22.34         4.86        8.96       16.40      3.280
     10  0.40       44.70         9.73       17.97       33.26      3.326
     12  0.48       53.65        11.69       21.61       40.23      3.353
     14  0.56       62.61        13.63       25.26       47.37      3.383
     16  0.64       71.56        15.55       28.93       54.68      3.418
     19  0.76       84.93        18.38       34.45       66.09      3.478
     22  0.88       98.19        21.14       40.02       77.00      3.500
     25  1.00      111.23        23.85       45.62       88.12      3.525

V = 7.0 m/s (CL 0.887, 1.07 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       17.84         3.78        6.75       11.40      2.279
     10  0.40       33.30         7.07       13.26       22.94      2.294
     12  0.48       37.28         8.21       15.82       27.72      2.310
     14  0.56       40.18         9.23       18.35       32.40      2.315
     16  0.64       42.89        10.20       20.87       36.12      2.257
     19  0.76       47.67        11.63       24.70       42.17      2.219
     22  0.88       53.21        13.10       28.59       48.95      2.225
     25  1.00       59.34        14.62       32.57       56.42      2.257

V = 7.5 m/s (CL 0.773, 1.14 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       19.47         4.18        7.55       13.21      2.642
     10  0.40       38.92         8.33       15.13       26.82      2.682
     12  0.48       46.58         9.91       18.14       32.43      2.702
     14  0.56       54.06        11.44       21.14       38.15      2.725
     16  0.64       61.21        12.92       24.13       43.50      2.719
     19  0.76       70.74        15.04       28.63       50.06      2.635
     22  0.88       79.20        17.13       33.19       57.73      2.624
     25  1.00       86.44        19.15       37.80       66.32      2.653

V = 12.0 m/s (CL 0.302, 1.83 x the 6.55 m/s stall speed)
  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da
      5  0.20       33.40         7.54       14.45       28.68      5.736
     10  0.40       66.84        15.09       29.03       58.24      5.824
     12  0.48       80.22        18.12       34.92       70.63      5.886
     14  0.56       93.63        21.14       40.86       83.51      5.965
     16  0.64      107.04        24.18       46.86       97.01      6.063
     19  0.76      127.20        28.74       55.97      118.54      6.239
     22  0.88      147.39        33.31       65.24      141.49      6.431
     25  1.00      167.65        37.89       74.69      165.28      6.611
```

### 6.6 p07_prop, p15_prop65, p16_climb_vs_thrust: thrust, power and the throttle law

Deliverable (b). Thrust and electrical power against airspeed and throttle; what the configured static thrust implies for rotation speed and efficiency; level-flight throttle and climb under the coded law and under T0·x·(x − V/V0) (`KN_THRUST_LAW=1`, droop `KN_THRUST_DR`). `p15`: power for a 65 mm disc and the static thrust a given electrical power can give. `p16`: climb against static thrust.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p07_prop.c -lm -o p07_prop && ./p07_prop > p07_prop.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p15_prop65.c -lm -o p15_prop65 && ./p15_prop65 > p15_prop65.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p16_climb_vs_thrust.c -lm -o p16_climb_vs_thrust && ./p16_climb_vs_thrust > p16_climb_vs_thrust.out
```

```

== 50 cm glider: T0 = 0.75 N, V0 = 13.0 m/s, D = 0.100 m, drive efficiency 0.48 ==
model as it stands: thrust N / electrical power W (without the 1.35 W of avionics) / T*V/P
   V m/s:        0.0               2.0               4.0               6.0               8.0              10.0              12.0       
  thr 0.25  0.188/  1.22/0.00  0.159/  1.34/0.24  0.130/  1.43/0.36  0.101/  1.42/0.43  0.072/  1.27/0.45  0.043/  0.92/0.47  0.014/  0.36/0.48
  thr 0.50  0.375/  3.45/0.00  0.317/  3.43/0.19  0.260/  3.34/0.31  0.202/  3.12/0.39  0.144/  2.66/0.43  0.087/  1.88/0.46  0.029/  0.73/0.48
  thr 0.75  0.562/  6.34/0.00  0.476/  6.02/0.16  0.389/  5.62/0.28  0.303/  5.03/0.36  0.216/  4.16/0.42  0.130/  2.88/0.45  0.043/  1.10/0.47
  thr 1.00  0.750/  9.75/0.00  0.635/  9.03/0.14  0.519/  8.18/0.25  0.404/  7.13/0.34  0.288/  5.75/0.40  0.173/  3.91/0.44  0.058/  1.47/0.47
static, full throttle: ideal (momentum) power 4.68 W, model electrical 9.75 W -> figure of merit x motor x controller = 0.48
implied rotation and zero-thrust advance ratio for a static thrust coefficient CT0 (T = CT0 rho n^2 D^4):
  CT0 = 0.08: n = 277 rev/s (16599 rpm), tip speed 87 m/s, J0 = V0/(n D) = 0.47; shaft power for CP0 = 0.04/0.05/0.06: 10.4/13.0/15.6 W, figure of merit 0.45/0.36/0.30
  CT0 = 0.10: n = 247 rev/s (14846 rpm), tip speed 78 m/s, J0 = V0/(n D) = 0.53; shaft power for CP0 = 0.04/0.05/0.06: 7.4/9.3/11.1 W, figure of merit 0.63/0.50/0.42
  CT0 = 0.12: n = 226 rev/s (13553 rpm), tip speed 71 m/s, J0 = V0/(n D) = 0.58; shaft power for CP0 = 0.04/0.05/0.06: 5.6/7.1/8.5 W, figure of merit 0.83/0.66/0.55
  CT0 = 0.14: n = 209 rev/s (12547 rpm), tip speed 66 m/s, J0 = V0/(n D) = 0.62; shaft power for CP0 = 0.04/0.05/0.06: 4.5/5.6/6.7 W, figure of merit 1.04/0.84/0.70

== EasyStar 3: T0 = 8.00 N, V0 = 22.0 m/s, D = 0.178 m, drive efficiency 0.60 ==
model as it stands: thrust N / electrical power W (without the 1.35 W of avionics) / T*V/P
   V m/s:        0.0               3.4               6.8              10.2              13.5              16.9              20.3       
  thr 0.25  2.000/ 19.09/0.00  1.692/ 20.38/0.28  1.385/ 21.30/0.44  1.077/ 20.94/0.52  0.769/ 18.48/0.56  0.462/ 13.35/0.58  0.154/  5.24/0.60
  thr 0.50  4.000/ 54.00/0.00  3.385/ 52.65/0.22  2.769/ 50.43/0.37  2.154/ 46.29/0.47  1.538/ 38.97/0.53  0.923/ 27.35/0.57  0.308/ 10.54/0.59
  thr 0.75  6.000/ 99.20/0.00  5.077/ 92.85/0.19  4.154/ 85.19/0.33  3.231/ 75.13/0.44  2.308/ 61.22/0.51  1.385/ 41.94/0.56  0.462/ 15.90/0.59
  thr 1.00  8.000/152.73/0.00  6.769/139.50/0.16  5.538/124.61/0.30  4.308/106.95/0.41  3.077/ 85.04/0.49  1.846/ 57.09/0.55  0.615/ 21.33/0.59
static, full throttle: ideal (momentum) power 91.64 W, model electrical 152.73 W -> figure of merit x motor x controller = 0.60
implied rotation and zero-thrust advance ratio for a static thrust coefficient CT0 (T = CT0 rho n^2 D^4):
  CT0 = 0.08: n = 285 rev/s (17110 rpm), tip speed 159 m/s, J0 = V0/(n D) = 0.43; shaft power for CP0 = 0.04/0.05/0.06: 203.0/253.8/304.6 W, figure of merit 0.45/0.36/0.30
  CT0 = 0.10: n = 255 rev/s (15303 rpm), tip speed 143 m/s, J0 = V0/(n D) = 0.48; shaft power for CP0 = 0.04/0.05/0.06: 145.3/181.6/217.9 W, figure of merit 0.63/0.50/0.42
  CT0 = 0.12: n = 233 rev/s (13970 rpm), tip speed 130 m/s, J0 = V0/(n D) = 0.53; shaft power for CP0 = 0.04/0.05/0.06: 110.5/138.1/165.8 W, figure of merit 0.83/0.66/0.55
  CT0 = 0.14: n = 216 rev/s (12934 rpm), tip speed 121 m/s, J0 = V0/(n D) = 0.57; shaft power for CP0 = 0.04/0.05/0.06: 87.7/109.6/131.6 W, figure of merit 1.04/0.84/0.70

-- 50 cm glider: level flight and climb under the two thrust laws --
law                         level thr @6.4 m/s   dT/dthr there (N)   T at thr 0.10 (N)   climb @thr = ctl cruise 0.33 (m/s)  climb gain d(climb)/dthr (m/s)   full-thr climb
code: T0 thr (1 - V/V0)        0.312 (ok 1)         0.381            +0.0381              +0.056                             3.08                  +2.150
T0 x (x - V/V0), dr = 0.0      0.714 (ok 1)         0.702            -0.0294              -1.271                             5.98                  +2.150
T0 x (x - V/V0), dr = 0.2      0.673 (ok 1)         0.646            -0.0338              -1.211                             5.44                  +2.150
T0 x (x - V/V0), dr = 0.3      0.653 (ok 1)         0.622            -0.0362              -1.168                             5.21                  +2.150
controller: cruise_throttle 0.33, throttle_per_climb 0.33 per m/s -> assumes d(climb)/dthr = 3.03 m/s

-- EasyStar 3: level flight and climb under the two thrust laws --
law                         level thr @8.4 m/s   dT/dthr there (N)   T at thr 0.10 (N)   climb @thr = ctl cruise 0.16 (m/s)  climb gain d(climb)/dthr (m/s)   full-thr climb
code: T0 thr (1 - V/V0)        0.156 (ok 1)         4.945            +0.4945              +0.025                             5.59                  +4.799
T0 x (x - V/V0), dr = 0.0      0.555 (ok 1)         5.826            -0.2255              -1.182                             7.03                  +4.799
T0 x (x - V/V0), dr = 0.2      0.506 (ok 1)         5.700            -0.2528              -1.191                             6.80                  +4.799
T0 x (x - V/V0), dr = 0.3      0.481 (ok 1)         5.640            -0.2666              -1.188                             6.70                  +4.799
controller: cruise_throttle 0.16, throttle_per_climb 0.18 per m/s -> assumes d(climb)/dthr = 5.56 m/s
```

```
propeller 100 mm (disc 0.00785 m2), drive efficiency 0.48 as configured
  V  0.00 m/s throttle 1.00: thrust 0.750 N, ideal (momentum) power  4.68 W, model motor power  9.75 W, with 0.30..0.45 drive efficiency 10.41..15.61 W
  V  5.57 m/s throttle 1.00: thrust 0.428 N, ideal (momentum) power  3.54 W, model motor power  7.38 W, with 0.30..0.45 drive efficiency  7.87..11.81 W
  V  6.40 m/s throttle 0.31: thrust 0.119 N, ideal (momentum) power  0.86 W, model motor power  1.79 W, with 0.30..0.45 drive efficiency  1.91.. 2.87 W
  2 A at 3.7 V (7.4 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.456 / 0.552 / 0.624 N
  3 A at 3.7 V (11.1 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.598 / 0.724 / 0.817 N
  4 A at 3.7 V (14.8 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.724 / 0.877 / 0.990 N
propeller 65 mm (disc 0.00332 m2), drive efficiency 0.48 as configured
  V  0.00 m/s throttle 1.00: thrust 0.750 N, ideal (momentum) power  7.20 W, model motor power 15.01 W, with 0.30..0.45 drive efficiency 16.01..24.01 W
  V  5.57 m/s throttle 1.00: thrust 0.428 N, ideal (momentum) power  4.53 W, model motor power  9.43 W, with 0.30..0.45 drive efficiency 10.06..15.09 W
  V  6.40 m/s throttle 0.31: thrust 0.119 N, ideal (momentum) power  0.97 W, model motor power  2.02 W, with 0.30..0.45 drive efficiency  2.16.. 3.24 W
  2 A at 3.7 V (7.4 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.342 / 0.415 / 0.468 N
  3 A at 3.7 V (11.1 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.448 / 0.543 / 0.613 N
  4 A at 3.7 V (14.8 W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = 0.543 / 0.658 / 0.743 N
EasyStar 3: 178 mm propeller, 154 W at rest: static thrust at overall efficiency 0.30 / 0.40 / 0.45 / 0.60 = 5.07 / 6.14 / 6.64 / 8.00 N (configured 8 N)
```

```
static thrust 0.750 N: full-throttle climb 2.27 m/s at V 5.57 m/s, pitch 27.3 deg; level throttle at 6.4 m/s 0.312
static thrust 0.613 N: full-throttle climb 1.68 m/s at V 5.73 m/s, pitch 20.3 deg; level throttle at 6.4 m/s 0.382
static thrust 0.543 N: full-throttle climb 1.38 m/s at V 5.78 m/s, pitch 17.1 deg; level throttle at 6.4 m/s 0.431
static thrust 0.448 N: full-throttle climb 0.98 m/s at V 5.84 m/s, pitch 12.9 deg; level throttle at 6.4 m/s 0.522
```

### 6.7 p08_static: static numbers under each variant

One line per airframe: trim, slowest glide, static margin, elevator power, lateral derivatives, level throttle, full-throttle climb, bank and speed 60 s and 180 s after 1° and 5° of rudder. `P08_RETRIM=1` retrims with elevator to the baseline speed. Lines are long (up to 425 characters).

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p08_static.c -lm -o p08_static
env <switches of the block heading> ./p08_static     # one run per block below, baseline first; collected in p08_variants.out
```

```
## model as it stands
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_USE_G=1 KN_CLB_PLANAR=1 KN_CLMAX_SCALE=1.15 KN_TAIL_INC_50=-1.216 KN_TAIL_INC_ES=-0.787
50cm      trim V 5.906 sink 0.871 L/D 6.71 | Vmin 5.141 (elev +2.8) sinkmin 0.765 | SM 0.2120 Cmde/deg 0.02068 dCLtrim/deg_elev 0.0976 | Clb -0.2457 Clp -0.3928 Clr 0.1763 Cnb 0.0907 Cnr -0.1324 spiral 0.01655 Clda 0.0000 | level thr 0.316 (elev -1.08) | full-thr climb 2.26 at V 5.54 | 1deg rudder 60s: bank 10.77 V 6.06; 180s: bank 10.77 V 6.06 | 5deg rudder 60s: bank 73.9 V 14.48
EasyStar  trim V 8.159 sink 0.840 L/D 9.66 | Vmin 6.617 (elev +3.4) sinkmin 0.678 | SM 0.1469 Cmde/deg 0.01731 dCLtrim/deg_elev 0.1179 | Clb -0.1501 Clp -0.4924 Clr 0.1633 Cnb 0.0704 Cnr -0.0764 spiral -0.00001 Clda 0.1889 | level thr 0.157 (elev -0.32) | full-thr climb 4.56 at V 6.94 | 1deg rudder 60s: bank 19.19 V 9.05; 180s: bank 19.24 V 9.06 | 5deg rudder 60s: bank 55.1 V 15.23
## KN_USE_G=1
50cm      trim V 7.061 sink 1.125 L/D 6.19 | Vmin 5.519 (elev +3.6) sinkmin 0.812 | SM 0.2043 Cmde/deg 0.02075 dCLtrim/deg_elev 0.1016 | Clb -0.1566 Clp -0.3845 Clr 0.1428 Cnb 0.1030 Cnr -0.1331 spiral 0.00614 Clda 0.0000 | level thr 0.316 (elev +1.13) | full-thr climb 1.99 at V 6.91 | 1deg rudder 60s: bank 15.26 V 7.44; 180s: bank 15.26 V 7.44 | 5deg rudder 60s: bank 73.1 V 16.37
EasyStar  trim V 9.440 sink 1.060 L/D 8.85 | Vmin 7.104 (elev +3.6) sinkmin 0.718 | SM 0.1403 Cmde/deg 0.01733 dCLtrim/deg_elev 0.1236 | Clb -0.1015 Clp -0.4872 Clr 0.1366 Cnb 0.0765 Cnr -0.0773 spiral -0.00260 Clda 0.1886 | level thr 0.157 (elev +1.11) | full-thr climb 4.80 at V 8.59 | 1deg rudder 60s: bank 19.25 V 10.51; 180s: bank 19.30 V 10.51 | 5deg rudder 60s: bank 52.5 V 16.86
## KN_CLP_SCALE=0.75
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.5523 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 10.34 V 6.08; 180s: bank 10.34 V 6.08 | 5deg rudder 60s: bank 75.9 V 16.20
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.6101 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 18.89 V 9.22; 180s: bank 18.96 V 9.23 | 5deg rudder 60s: bank 57.3 V 17.11
## KN_CLP_SCALE=0.52
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.3897 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 11.00 V 6.11; 180s: bank 11.00 V 6.11 | 5deg rudder 60s: bank 81.9 V 18.48
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.4264 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 23.25 V 9.75; 180s: bank 23.29 V 9.75 | 5deg rudder 60s: bank 68.5 V 21.24
## KN_DOWNWASH_SCALE=0.72
50cm      trim V 7.374 sink 1.201 L/D 6.06 | Vmin 5.074 (elev +5.9) sinkmin 0.739 | SM 0.2192 Cmde/deg 0.02077 dCLtrim/deg_elev 0.0948 | Clb -0.2678 Clp -0.7164 Clr 0.1657 Cnb 0.1112 Cnr -0.1354 spiral 0.01782 Clda 0.0000 | level thr 0.312 (elev +1.70) | full-thr climb 1.85 at V 7.30 | 1deg rudder 60s: bank 12.04 V 7.61; 180s: bank 12.04 V 7.61 | 5deg rudder 60s: bank 73.1 V 16.62
EasyStar  trim V 9.790 sink 1.124 L/D 8.65 | Vmin 6.587 (elev +5.3) sinkmin 0.662 | SM 0.1482 Cmde/deg 0.01734 dCLtrim/deg_elev 0.1170 | Clb -0.1555 Clp -0.8019 Clr 0.1616 Cnb 0.0802 Cnr -0.0794 spiral -0.00061 Clda 0.3165 | level thr 0.156 (elev +1.51) | full-thr climb 4.81 at V 9.06 | 1deg rudder 60s: bank 12.25 V 10.23; 180s: bank 12.26 V 10.23 | 5deg rudder 60s: bank 49.3 V 16.31
## KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.071 (elev +3.0) sinkmin 0.739 | SM 0.2282 Cmde/deg 0.02072 dCLtrim/deg_elev 0.0908 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -1.16) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.66 V 6.02; 180s: bank 9.66 V 6.02 | 5deg rudder 60s: bank 63.4 V 11.40
EasyStar  trim V 8.163 sink 0.829 L/D 9.79 | Vmin 6.590 (elev +3.5) sinkmin 0.662 | SM 0.1561 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1110 | Clb -0.1569 Clp -0.8097 Clr 0.1933 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.33) | full-thr climb 4.58 at V 7.00 | 1deg rudder 60s: bank 16.32 V 8.78; 180s: bank 16.44 V 8.79 | 5deg rudder 60s: bank 46.2 V 12.91
## KN_DOWNWASH_SCALE=0.72 P08_RETRIM=1
  (retrimmed with +2.86 deg of elevator) 50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.071 (elev +3.0) sinkmin 0.739 | SM 0.2282 Cmde/deg 0.02072 dCLtrim/deg_elev 0.0908 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev +1.70) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.66 V 6.02; 180s: bank 9.66 V 6.02 | 5deg rudder 60s: bank 63.4 V 11.40
  (retrimmed with +1.83 deg of elevator) EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.590 (elev +3.5) sinkmin 0.662 | SM 0.1561 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1110 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev +1.51) | full-thr climb 4.58 at V 7.00 | 1deg rudder 60s: bank 16.33 V 8.78; 180s: bank 16.45 V 8.79 | 5deg rudder 60s: bank 46.2 V 12.91
## KN_TAIL_Q=0.8 P08_RETRIM=1
  (retrimmed with +0.44 deg of elevator) 50cm      trim V 5.905 sink 0.836 L/D 7.00 | Vmin 5.071 (elev +1.9) sinkmin 0.725 | SM 0.1200 Cmde/deg 0.01657 dCLtrim/deg_elev 0.1381 | Clb -0.2673 Clp -0.7280 Clr 0.1993 Cnb 0.0702 Cnr -0.1109 spiral 0.01566 Clda 0.0000 | level thr 0.304 (elev -0.27) | full-thr climb 2.29 at V 5.56 | 1deg rudder 60s: bank 9.11 V 6.05; 180s: bank 9.11 V 6.05 | 5deg rudder 60s: bank 70.5 V 14.75
  (retrimmed with +0.18 deg of elevator) EasyStar  trim V 8.161 sink 0.816 L/D 9.95 | Vmin 6.592 (elev +2.2) sinkmin 0.655 | SM 0.0762 Cmde/deg 0.01386 dCLtrim/deg_elev 0.1818 | Clb -0.1554 Clp -0.8096 Clr 0.1921 Cnb 0.0544 Cnr -0.0645 spiral -0.00043 Clda 0.3172 | level thr 0.153 (elev -0.01) | full-thr climb 4.58 at V 6.98 | 1deg rudder 60s: bank 13.99 V 8.85; 180s: bank 14.06 V 8.86 | 5deg rudder 60s: bank 48.7 V 15.67
## KN_WING_K_EXTRA=0.02
50cm      trim V 5.859 sink 0.931 L/D 6.21 | Vmin 5.061 (elev +1.9) sinkmin 0.832 | SM 0.1534 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1351 | Clb -0.2732 Clp -0.7322 Clr 0.2054 Cnb 0.1005 Cnr -0.1369 spiral 0.01676 Clda 0.0000 | level thr 0.338 (elev -0.82) | full-thr climb 2.20 at V 5.55 | 1deg rudder 60s: bank 9.44 V 6.01; 180s: bank 9.44 V 6.01 | 5deg rudder 60s: bank 67.6 V 13.49
EasyStar  trim V 8.083 sink 0.925 L/D 8.68 | Vmin 6.581 (elev +2.4) sinkmin 0.790 | SM 0.1102 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1572 | Clb -0.1574 Clp -0.8125 Clr 0.1952 Cnb 0.0751 Cnr -0.0804 spiral -0.00200 Clda 0.3175 | level thr 0.174 (elev -0.30) | full-thr climb 4.50 at V 6.96 | 1deg rudder 60s: bank 14.69 V 8.74; 180s: bank 14.76 V 8.75 | 5deg rudder 60s: bank 45.8 V 13.89
## KN_PROP_DRAG_AREA=0.0008 KN_APPLY=1
50cm      trim V 5.895 sink 0.978 L/D 5.95 | Vmin 5.063 (elev +2.0) sinkmin 0.816 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01750 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.00 V 6.03; 180s: bank 9.00 V 6.03 | 5deg rudder 60s: bank 60.7 V 11.68
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_PROP_DRAG_AREA=0.0025 KN_APPLY=2
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.155 sink 0.939 L/D 8.63 | Vmin 6.591 (elev +2.6) sinkmin 0.720 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 13.52 V 8.70; 180s: bank 13.56 V 8.71 | 5deg rudder 60s: bank 41.7 V 12.95
## KN_STATIC_THRUST_SCALE=0.65 KN_ZERO_SPEED_SCALE=0.81
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.621 (elev -0.76) | full-thr climb 0.75 at V 5.86 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.280 (elev -0.23) | full-thr climb 2.30 at V 7.95 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_THRUST_Z=0.10 KN_APPLY=2
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.158 (elev +1.66) | full-thr climb 2.99 at V 13.86 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_TORQUE_PER_THRUST=0.008 KN_APPLY=1
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_FLAP_CLMAX=0.6
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.070 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.594 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_STALL_WIDTH_DEG=12
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.063 (elev +2.4) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.586 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
## KN_CM_STALL=0.15
50cm      trim V 5.905 sink 0.855 L/D 6.83 | Vmin 5.069 (elev +2.0) sinkmin 0.739 | SM 0.1568 Cmde/deg 0.02072 dCLtrim/deg_elev 0.1321 | Clb -0.2721 Clp -0.7289 Clr 0.2041 Cnb 0.0943 Cnr -0.1350 spiral 0.01749 Clda 0.0000 | level thr 0.312 (elev -0.76) | full-thr climb 2.27 at V 5.57 | 1deg rudder 60s: bank 9.72 V 6.06; 180s: bank 9.72 V 6.06 | 5deg rudder 60s: bank 68.8 V 13.92
EasyStar  trim V 8.161 sink 0.829 L/D 9.79 | Vmin 6.592 (elev +2.6) sinkmin 0.662 | SM 0.1136 Cmde/deg 0.01732 dCLtrim/deg_elev 0.1525 | Clb -0.1569 Clp -0.8098 Clr 0.1934 Cnb 0.0717 Cnr -0.0784 spiral -0.00156 Clda 0.3172 | level thr 0.156 (elev -0.23) | full-thr climb 4.58 at V 6.99 | 1deg rudder 60s: bank 15.65 V 8.90; 180s: bank 15.73 V 8.90 | 5deg rudder 60s: bank 47.2 V 14.29
```

### 6.8 p09_power_effects: reaction torque and thrust line

`KN_TORQUE_PER_THRUST` (m, rolling moment per newton of thrust) on the 50 cm; `KN_THRUST_Z` (m, thrust line above the centre of gravity) on the EasyStar and the 50 cm. The probe sets the switches itself.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p09_power_effects.c -lm -o p09_power_effects && ./p09_power_effects > p09_power_effects.out
```

```
50 cm glider, full throttle, reaction torque of a right-hand propeller (rolls left):
  Q/T = 0.000 m (Q = 0.00 mN m at T = 0.428 N, Cl = 0.0000): hands off, bank and heading change after 2 / 5 / 10 s:  -0.0/-0.0 deg  -0.0/-0.0 deg  -0.0/-0.0 deg; climb after 10 s 2.27 m/s
      rudder that holds the wings level in this climb: 0.00 deg (0% of travel), sideslip 0.00 deg, bank 0.00 deg
  Q/T = 0.004 m (Q = 1.71 mN m at T = 0.428 N, Cl = 0.0033): hands off, bank and heading change after 2 / 5 / 10 s:  -12.1/-16.1 deg  -32.9/-124.0 deg  -39.1/-22.0 deg; climb after 10 s 1.00 m/s
      rudder that holds the wings level in this climb: 1.04 deg (4% of travel), sideslip -0.70 deg, bank -0.00 deg
  Q/T = 0.008 m (Q = 3.43 mN m at T = 0.428 N, Cl = 0.0066): hands off, bank and heading change after 2 / 5 / 10 s:  -23.0/-30.9 deg  -37.7/-173.2 deg  -41.8/-91.6 deg; climb after 10 s 0.85 m/s
      rudder that holds the wings level in this climb: 2.08 deg (8% of travel), sideslip -1.40 deg, bank 0.00 deg
  Q/T = 0.012 m (Q = 5.14 mN m at T = 0.428 N, Cl = 0.0098): hands off, bank and heading change after 2 / 5 / 10 s:  -32.1/-43.5 deg  -40.3/158.4 deg  -44.3/-132.0 deg; climb after 10 s 0.63 m/s
      rudder that holds the wings level in this climb: 3.12 deg (12% of travel), sideslip -2.10 deg, bank 0.00 deg
EasyStar 3, thrust line above the centre of gravity:
  thrust line 0.00 m above the CG:
    hands off (neutral elevator):  thr 0.00: V 8.16 m/s climb -0.83 | thr 0.25: V 8.15 m/s climb +0.55 | thr 0.50: V 8.01 m/s climb +1.94 | thr 0.75: V 7.70 m/s climb +3.32 | thr 1.00: V 6.99 m/s climb +4.58 |
    elevator that holds 8.4 m/s:  thr 0.00: -0.25 deg (climb -0.86) | thr 0.25: -0.25 deg (climb +0.53) | thr 0.50: -0.36 deg (climb +1.94) | thr 0.75: -0.60 deg (climb +3.36) | thr 1.00: -0.96 deg (climb +4.80) |
  thrust line 0.05 m above the CG:
    hands off (neutral elevator):  thr 0.00: V 8.16 m/s climb -0.83 | thr 0.25: V 9.47 m/s climb +0.38 | thr 0.50: V 10.46 m/s climb +1.64 | thr 0.75: V 11.23 m/s climb +2.91 | thr 1.00: V 11.86 m/s climb +4.16 |
    elevator that holds 8.4 m/s:  thr 0.00: -0.25 deg (climb -0.86) | thr 0.25: +1.25 deg (climb +0.52) | thr 0.50: +2.64 deg (climb +1.92) | thr 0.75: +3.90 deg (climb +3.33) | thr 1.00: +5.03 deg (climb +4.75) |
  thrust line 0.10 m above the CG:
    hands off (neutral elevator):  thr 0.00: V 8.16 m/s climb -0.83 | thr 0.25: V 10.48 m/s climb +0.16 | thr 0.50: V 11.96 m/s climb +1.17 | thr 0.75: V 13.03 m/s climb +2.11 | thr 1.00: V 13.86 m/s climb +2.99 |
    elevator that holds 8.4 m/s:  thr 0.00: -0.25 deg (climb -0.86) | thr 0.25: +2.75 deg (climb +0.51) | thr 0.50: +5.64 deg (climb +1.89) | thr 0.75: +8.41 deg (climb +3.28) | thr 1.00: +11.04 deg (climb +4.68) |
50 cm glider, thrust line above the centre of gravity:
  thrust line 0.01 m above the CG:
    hands off (neutral elevator):  thr 0.00: V 5.90 m/s climb -0.86 | thr 0.25: V 6.24 m/s climb -0.16 | thr 0.50: V 6.50 m/s climb +0.55 | thr 0.75: V 6.72 m/s climb +1.27 | thr 1.00: V 6.90 m/s climb +1.99 |
    elevator that holds 8.4 m/s:  thr 0.00: -2.60 deg (climb -1.55) | thr 0.25: -2.37 deg (climb -0.86) | thr 0.50: -2.16 deg (climb -0.16) | thr 0.75: -1.96 deg (climb +0.53) | thr 1.00: -1.78 deg (climb +1.24) |
```

### 6.9 p10_neuralfoil: computed section data for comparison

NeuralFoil 0.4.3 with aerosandbox 4.3.3 from PyPI in `ext/venv` (a neural surrogate of XFoil: computed, not measured; its own confidence figure is printed; the flat plate rows have low confidence and are not used).

```
ext/venv/bin/python p10_neuralfoil.py > p10_neuralfoil.out
```

```
flat plate, 3% thick                   Re   44000: slope  8.14/rad, alpha0 +0.00 deg, clmax 0.97 at 20.0 deg, cl 3 deg past it 0.97, cd_min 0.0174 (cl -0.00), cd at cl 0.7: 0.1168, cd at cl 0.9: 0.2353, cm(c/4) at cl 0.7: -0.037, confidence at cl 0.7: 0.35
flat plate, 3% thick                   Re  113000: slope  8.81/rad, alpha0 +0.08 deg, clmax 0.97 at 20.0 deg, cl 3 deg past it 0.97, cd_min 0.0122 (cl -0.00), cd at cl 0.7: 0.0732, cd at cl 0.9: 0.2324, cm(c/4) at cl 0.7: -0.013, confidence at cl 0.7: 0.43
cambered plate, 4% camber, 3% thick    Re   44000: slope  8.63/rad, alpha0 -1.02 deg, clmax 1.13 at 7.0 deg, cl 3 deg past it 0.96, cd_min 0.0234 (cl 0.41), cd at cl 0.7: 0.0253, cd at cl 0.9: 0.0326, cm(c/4) at cl 0.7: -0.067, confidence at cl 0.7: 0.92
cambered plate, 4% camber, 3% thick    Re  113000: slope  9.52/rad, alpha0 -1.31 deg, clmax 1.16 at 20.0 deg, cl 3 deg past it 1.16, cd_min 0.0153 (cl 0.74), cd at cl 0.7: 0.0153, cd at cl 0.9: 0.0230, cm(c/4) at cl 0.7: -0.114, confidence at cl 0.7: 0.96
Clark Y (11.7% thick, flat-bottomed)   Re   44000: slope  7.70/rad, alpha0 -0.31 deg, clmax 1.01 at 20.0 deg, cl 3 deg past it 1.01, cd_min 0.0277 (cl -0.05), cd at cl 0.7: 0.0481, cd at cl 0.9: 0.0803, cm(c/4) at cl 0.7: -0.076, confidence at cl 0.7: 0.98
Clark Y (11.7% thick, flat-bottomed)   Re  113000: slope  7.00/rad, alpha0 -3.03 deg, clmax 1.39 at 11.5 deg, cl 3 deg past it 1.33, cd_min 0.0157 (cl 0.73), cd at cl 0.7: 0.0157, cd at cl 0.9: 0.0161, cm(c/4) at cl 0.7: -0.089, confidence at cl 0.7: 0.99

model wing 'section' for comparison (2D equivalents): slope 2 pi = 6.28/rad before the finite-wing factor, alpha0 -4.00 deg, cm -0.080,
  cd0 0.0299 at Re 44k and 0.0186 at Re 113k, constant with cl until the stall; wing CLmax 0.95 / 1.00; cl 3 deg past the stall 0.45 / 0.41
```

### 6.10 Stock tests of the repository against model variants

`build_stock_tests.sh` compiles `aircraft_var.c` and links the unmodified `sim/tests/aircraft_test.c`, `simulator/tests/flight_test.cpp` and `simulator/tests/autopilot_test.cpp` against it and the prebuilt libraries in `$B`. `run_variant.sh <label> KN_...` runs the three and keeps `variant_<label>.out` (all of the first two, failures of the third) and `variant_<label>.out.full` (verbose autopilot log). `summarize.py` condenses verbose logs into the range of each check over the runs.

The variants: `thrustlaw` A5; `lattice` A1 (`KN_USE_G`: strip lift from the influence matrix; `KN_CLB_PLANAR`: the flat-wing sideslip rolling moment the strips cannot hold; `KN_CLMAX_SCALE=1.15`: section limit raised so that the whole-wing maximum stays where it was; `KN_TAIL_INC_*`: tail incidence reset in degrees for the same glide speed); `flap`, `stallwide`, `flapstall`, `cmstall` A3 and A9; `thrustz05`, `thrustz10` A7; `torque` A8; `downwash` A4; `battlow` A2; `tailq` tail dynamic pressure 0.8; `propdrag` A10; `kextra` +0.02 on the wing's CL² drag factor.

```
./build_stock_tests.sh
./run_variant.sh base
./run_variant.sh thrustlaw KN_THRUST_LAW=1 KN_THRUST_DR=0.2
./run_batch1.sh          # the other thirteen, one after the other; switches in the table below
python3 summarize.py variant_base.out.full variant_<label>.out.full
```

Switches and failure lines of every variant (`grep -E 'switches|FAIL|failure'`, at most 14 lines each):

`variant_base.out`
```
### switches: 
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_base.out.full)
0 failures
```
`variant_thrustlaw.out`
```
### switches: KN_THRUST_LAW=1 KN_THRUST_DR=0.2
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_thrustlaw.out.full)
0 failures
```
`variant_lattice.out`
```
### switches: KN_USE_G=1 KN_CLB_PLANAR=1 KN_CLMAX_SCALE=1.15 KN_TAIL_INC_50=-1.216 KN_TAIL_INC_ES=-0.787
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_lattice.out.full)
  FAIL circle: least bank, deg                         -33.039  [-5, 5]
  FAIL circle: most bank, deg                           53.082  [-5, 5]
  FAIL circle: least bank, deg                         -33.938  [-5, 5]
  FAIL circle: most bank, deg                           55.041  [-5, 5]
  FAIL circle: least bank, deg                         -33.100  [-5, 5]
  FAIL circle: most bank, deg                           55.108  [-5, 5]
  FAIL circle: least bank, deg                         -33.308  [-5, 5]
  FAIL circle: most bank, deg                           54.478  [-5, 5]
  FAIL circle: least bank, deg                         -33.640  [-5, 5]
  FAIL circle: most bank, deg                           54.255  [-5, 5]
[first 14 of 65 lines; the rest is in variant_lattice.out]
```
`variant_flap.out`
```
### switches: KN_FLAP_CLMAX=0.6
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_flap.out.full)
0 failures
```
`variant_stallwide.out`
```
### switches: KN_STALL_WIDTH_DEG=12
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_stallwide.out.full)
0 failures
```
`variant_flapstall.out`
```
### switches: KN_FLAP_CLMAX=0.6 KN_STALL_WIDTH_DEG=12
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_flapstall.out.full)
0 failures
```
`variant_cmstall.out`
```
### switches: KN_CM_STALL=0.15
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_cmstall.out.full)
0 failures
```
`variant_thrustz05.out`
```
### switches: KN_THRUST_Z=0.05 KN_APPLY=2
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_thrustz05.out.full)
0 failures
```
`variant_thrustz10.out`
```
### switches: KN_THRUST_Z=0.10 KN_APPLY=2
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_thrustz10.out.full)
0 failures
```
`variant_torque.out`
```
### switches: KN_TORQUE_PER_THRUST=0.008 KN_APPLY=1
  FAIL full-throttle climb rate, m/s                     0.742  [2, 4]
  FAIL full-throttle power (sizing: 7 to 10), W          6.403  [6.8, 10.2]
2 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_torque.out.full)
0 failures
```
`variant_downwash.out`
```
### switches: KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007
  FAIL 5 deg rudder: spiral dive airspeed, m/s          11.397  [12, 30]
  FAIL full-throttle climb rate, m/s                     1.694  [2.5, 6]
2 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_downwash.out.full)
0 failures
```
`variant_battlow.out`
```
### switches: KN_STATIC_THRUST_SCALE=0.65 KN_ZERO_SPEED_SCALE=0.81
  FAIL full-throttle climb rate, m/s                     0.752  [2, 4]
  FAIL full-throttle power (sizing: 7 to 10), W          4.673  [6.8, 10.2]
  FAIL full-throttle climb rate, m/s                     2.299  [2.5, 6]
3 failure(s)
  FAIL   height after 20 s of climb, m                  11.625  [15, 80]
1 failures
## autopilot_test -v (failures only shown below; full log in variant_battlow.out.full)
  FAIL stick back climbs                                 0.000  [1, 1]
  FAIL level: lowest height, m                          -4.785  [-4.5, 2.5]
  FAIL stick back climbs                                 0.000  [1, 1]
  FAIL autopilot flies                                   0.000  [1, 1]
  FAIL still flying                                      0.000  [1, 1]
  FAIL level: lowest height, m                        999999990.000  [-4.5, 2.5]
[first 14 of 46 lines; the rest is in variant_battlow.out]
```
`variant_tailq.out`
```
### switches: KN_TAIL_Q=0.8 KN_TAIL_INC_50=-0.242 KN_TAIL_INC_ES=-0.099
0 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_tailq.out.full)
0 failures
```
`variant_propdrag.out`
```
### switches: KN_PROP_DRAG_AREA=0.0008 KN_APPLY=1
  FAIL glide ratio (sizing: 7.0 to 9.3)                  5.946  [6.5, 9.3]
  FAIL 5 deg rudder: spiral dive airspeed, m/s          11.676  [12, 30]
2 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_propdrag.out.full)
0 failures
```
`variant_kextra.out`
```
### switches: KN_WING_K_EXTRA=0.02
  FAIL glide ratio (sizing: 7.0 to 9.3)                  6.214  [6.5, 9.3]
1 failure(s)
0 failures
## autopilot_test -v (failures only shown below; full log in variant_kextra.out.full)
0 failures
```

Fixed-rudder and elevator checks across the variants (50 cm 1° rudder bank, EasyStar 1° rudder bank | 50 cm 5° rudder speed, m/s | 50 cm 2° down elevator speed, m/s | hands-off throw distance, m: 50 cm | EasyStar):

```
base.out              9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
battlow.out           9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
cmstall.out           9.721 15.653  | 13.922  | 7.528  | throw 18.157 | throw 17.798
downwash.out          9.664 16.324  | 11.397  | 6.814  | throw 17.454 | throw 16.833
flap.out              9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
flapstall.out         9.721 15.653  | 13.922  | 7.528  | throw 18.186 | throw 17.798
kextra.out            9.435 14.695  | 13.494  | 7.488  | throw 17.054 | throw 17.261
lattice.out           10.774 19.186  | 14.478  | 6.917  | throw 17.552 | throw 16.857
propdrag.out          9.004 15.653  | 11.676  | 7.503  | throw 16.886 | throw 17.798
stallwide.out         9.721 15.653  | 13.922  | 7.528  | throw 18.186 | throw 17.798
tailq.out             9.111 13.993  | 14.754  | 7.738  | throw 18.465 | throw 18.531
thrustlaw.out         9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
thrustz05.out         9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
thrustz10.out         9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
torque.out            9.721 15.653  | 13.922  | 7.528  | throw 18.148 | throw 17.798
```

Autopilot checks, baseline against the lattice-coupled wing and against end-of-charge thrust (range over the runs, F = failures/runs; rows with a failure, and the EasyStar bank rows):

```
airframe  check                                                          base                   lattice                   battlow
50cm      level: lowest height, m                       -1.91..    0.32 F0/15     -3.49..    0.31 F0/15     -9.39..999999990.00 F4/15
50cm      level: highest height, m                       0.24..    1.51 F0/15      0.24..    2.63 F0/15  -1000000010.00..    1.57 F3/15
50cm      level: lowest speed, share of cruise           0.84..    1.01 F0/15      0.63..    1.01 F0/15      0.84..156249997.67 F2/15
50cm      level: highest speed, share of cruise          0.98..    1.41 F0/15      0.98..    1.59 F3/15  -156249997.67..    1.45 F2/15
50cm      level: bank to the left, deg                  -9.64..    0.70 F0/15    -83.99..    0.64 F10/15    -34.04..1000000000.00 F3/15
50cm      level: bank to the right, deg                 -0.02..    7.44 F0/15     -0.06..   87.98 F10/15  -1000000000.00..    6.64 F3/15
50cm      circle: least bank, deg                       -7.28..    0.39 F0/15   -102.25..  -18.74 F15/15     -6.71..999999978.78 F2/15
50cm      circle: most bank, deg                         0.83..    8.01 F0/15    -18.22..   68.43 F15/15  -1000000030.00..    6.92 F2/15
50cm      circle: lowest height, m                      -1.66..    0.42 F0/15     -4.19..    0.42 F0/15     -7.51..999999990.00 F3/15
50cm      circle: highest height, m                     -0.11..    2.25 F0/15      0.33..    3.00 F0/15  -1000000010.00..    1.81 F2/15
50cm      stick back climbs                              1.00..    1.00 F0/15      1.00..    1.00 F0/15      0.00..    1.00 F5/15
50cm      largest bank, deg                              2.46..    2.96 F0/4      78.66..   84.62 F4/4       2.92..    3.45 F0/4 
50cm      largest bank after 4 s, deg                   32.66..   32.72 F0/2      55.24..   64.67 F2/2      33.31..   34.91 F0/2 
50cm      height lost, m                                 2.41..    2.58 F0/2       2.46..    2.65 F0/2       4.81..    5.56 F0/2 
EasyStar  level: bank to the left, deg                  -2.82..    0.78 F0/15     -3.75..    0.67 F0/15     -2.10..    0.34 F0/15
EasyStar  level: bank to the right, deg                 -0.57..    3.08 F0/15     -0.57..    4.12 F0/15     -0.21..    2.57 F0/15
EasyStar  circle: least bank, deg                       -2.50..    0.17 F0/15     -3.17..    0.33 F0/15     -2.54..    0.26 F0/15
EasyStar  circle: most bank, deg                         0.66..    2.78 F0/15      0.77..    3.33 F0/15      0.56..    3.10 F0/15
EasyStar  largest bank, deg                              1.35..    2.28 F0/4       1.73..    2.38 F0/4       1.32..    1.78 F0/4 
EasyStar  largest bank after 4 s, deg                   32.12..   32.22 F0/2      32.75..   32.87 F0/2      31.86..   32.37 F0/2 
EasyStar  height lost, m                                 2.47..    2.54 F0/2       2.67..    2.87 F0/2       3.26..    4.32 F0/2 
```

Rescue and fault checks, baseline against thrust law, 12° blend, downwash, torque:

```
airframe  check                                                          base                 thrustlaw                 stallwide                  downwash                    torque
50cm      height range, m                                1.88..    3.79 F0/4       1.49..    3.61 F0/4       1.88..    3.79 F0/4       1.89..    3.72 F0/4       1.89..    3.79 F0/4 
50cm      largest bank after 4 s, deg                   32.66..   32.72 F0/2      34.90..   35.26 F0/2      32.66..   32.72 F0/2      32.53..   32.91 F0/2      30.73..   33.49 F0/2 
50cm      height lost, m                                 2.41..    2.58 F0/2       3.05..    3.31 F0/2       2.41..    2.58 F0/2       2.49..    2.55 F0/2       2.41..    2.58 F0/2 
EasyStar  height range, m                                1.70..    4.12 F0/5       1.88..    3.48 F0/5       1.70..    4.12 F0/5       1.71..    4.12 F0/5       1.70..    4.12 F0/5 
EasyStar  largest bank after 4 s, deg                   32.12..   32.22 F0/2      32.74..   33.74 F0/2      32.12..   32.22 F0/2      32.41..   32.50 F0/2      32.12..   32.22 F0/2 
EasyStar  height lost, m                                 2.47..    2.54 F0/2       4.97..    4.99 F0/2       2.47..    2.54 F0/2       2.68..    2.89 F0/2       2.47..    2.54 F0/2 
```

### 6.11 p11_bankloop: what breaks the 50 cm bank loop, and at which gain

A reduced copy of `holds()` from the stock autopilot test (climb by hand to 30 m, autopilot on, 15 s, 60 s level, 20° circle, 8 s, 60 s), seed 1, wind 0, 2 and 4 m/s, printing bank ranges. Linked against `aircraft_var.c` and the prebuilt simulator, supervisor and flight software. `KN_CLP_SCALE` scales only the roll-rate part of each wing strip's angle. `p11_bankloop_gain` is the same probe linked with `control_gain.c`, a copy of `flight/src/control.c` whose only changes are that the 50 cm `rudder_per_roll` and `MAX_AILERON` can be set from the environment (`diff <(sed 1d control_gain.c) $R/flight/src/control.c` shows them); with nothing set it reproduces the baseline line for line.

```
gcc -std=c17 -O2 -Wno-unused-function -I$R/sim/include -I. -c aircraft_var.c -o aircraft_var_new.o
g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include p11_bankloop.cpp \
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
KN_FLAP_CLMAX=0.6 P_MAX_AILERON=1.0 ./var_autopilot_test_gain -v > gain_flap_ail10.full     # 0 failures in all three; summarize.py shows identical ranges
```

Model as it stands:

```
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.28..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.39..  +0.90 deg (band +-5) | flying
  EasyStar wind 0 seed 1: engaged 1 | level bank   -0.13..  +0.12 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   -0.02..  +0.80 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -3.05..  +2.94 deg (band -9..+9), roll rate  -47.2.. +38.0 deg/s | circle bank error   -3.11..  +3.68 deg (band +-10) | flying
  EasyStar wind 2 seed 1: engaged 1 | level bank   -0.65..  +1.16 deg (band -9..+9), roll rate   -6.6..  +5.0 deg/s | circle bank error   -0.92..  +1.51 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -6.39..  +6.11 deg (band -13..+13), roll rate  -85.9.. +73.3 deg/s | circle bank error   -7.28..  +7.35 deg (band +-15) | flying
  EasyStar wind 4 seed 1: engaged 1 | level bank   -1.37..  +2.48 deg (band -13..+13), roll rate  -14.4..  +9.5 deg/s | circle bank error   -2.36..  +2.76 deg (band +-15) | flying
```

```
## KN_CLP_SCALE=0.9
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.28..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.38..  +0.88 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -3.82..  +3.60 deg (band -9..+9), roll rate  -58.3.. +45.2 deg/s | circle bank error   -3.23..  +3.85 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -7.37..  +6.98 deg (band -13..+13), roll rate -100.7.. +93.1 deg/s | circle bank error   -7.30..  +8.15 deg (band +-15) | flying
## KN_CLP_SCALE=0.8
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.28..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.39..  +0.88 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -5.20..  +4.60 deg (band -9..+9), roll rate  -73.0.. +59.5 deg/s | circle bank error   -3.68..  +4.09 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -9.48..  +9.22 deg (band -13..+13), roll rate -122.8..+126.1 deg/s | circle bank error   -7.06..  +9.10 deg (band +-15) | flying
## KN_CLP_SCALE=0.7
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   +0.37..  +0.90 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -7.32..  +6.07 deg (band -9..+9), roll rate  -93.4.. +90.6 deg/s | circle bank error   -5.33..  +5.49 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -13.11.. +12.17 deg (band -13..+13), roll rate -176.7..+167.9 deg/s | circle bank error   -8.64..  +9.92 deg (band +-15) | flying
## KN_CLP_SCALE=0.6
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.3..  +0.2 deg/s | circle bank error   +0.30..  +0.95 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank  -17.95.. +16.52 deg (band -9..+9), roll rate -224.7..+219.8 deg/s | circle bank error  -10.81.. +11.20 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -28.21.. +36.19 deg (band -13..+13), roll rate -309.7..+320.8 deg/s | circle bank error  -21.85.. +16.78 deg (band +-15) | flying
## KN_CLP_SCALE=0.52
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.30..  -0.01 deg (band -5..+5), roll rate   -0.3..  +0.3 deg/s | circle bank error  -30.07.. +16.46 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank  -29.17.. +31.07 deg (band -9..+9), roll rate -385.6..+384.6 deg/s | circle bank error  -34.50.. +21.94 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -37.00.. +35.59 deg (band -13..+13), roll rate -433.1..+454.8 deg/s | circle bank error  -32.23.. +29.76 deg (band +-15) | flying
## KN_CLP_SCALE=0.52 both airframes
  EasyStar wind 0 seed 1: engaged 1 | level bank   -0.13..  +0.13 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   +0.16..  +0.81 deg (band +-5) | flying
  EasyStar wind 2 seed 1: engaged 1 | level bank   -0.91..  +1.33 deg (band -9..+9), roll rate   -8.2..  +6.4 deg/s | circle bank error   -0.89..  +1.59 deg (band +-10) | flying
  EasyStar wind 4 seed 1: engaged 1 | level bank   -2.02..  +2.88 deg (band -13..+13), roll rate  -17.9.. +12.4 deg/s | circle bank error   -2.40..  +2.96 deg (band +-15) | flying
```

```
## lattice-coupled wing (KN_USE_G=1 KN_CLB_PLANAR=1 KN_CLMAX_SCALE=1.15 KN_TAIL_INC_50=-1.216 KN_TAIL_INC_ES=-0.787)
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.01 deg (band -5..+5), roll rate   -0.3..  +0.2 deg/s | circle bank error  -33.04.. +53.08 deg (band +-5) | flying
  EasyStar wind 0 seed 1: engaged 1 | level bank   -0.14..  +0.10 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.11..  +1.00 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank  -31.00.. +77.49 deg (band -9..+9), roll rate -481.7..+486.4 deg/s | circle bank error  -23.75.. +57.75 deg (band +-10) | flying
  EasyStar wind 2 seed 1: engaged 1 | level bank   -1.13..  +1.48 deg (band -9..+9), roll rate   -8.8..  +7.3 deg/s | circle bank error   -1.18..  +1.90 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -80.78.. +37.45 deg (band -13..+13), roll rate -532.2..+513.4 deg/s | circle bank error  -80.18.. +63.38 deg (band +-15) | flying
  EasyStar wind 4 seed 1: engaged 1 | level bank   -2.32..  +3.28 deg (band -13..+13), roll rate  -20.0.. +13.7 deg/s | circle bank error   -2.96..  +3.14 deg (band +-15) | flying
## lattice-coupled wing, roll-rate angle scaled 1.86 so that Clp returns to the code's value
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.28..  -0.01 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.63..  +1.23 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -2.95..  +2.59 deg (band -9..+9), roll rate  -35.1.. +30.8 deg/s | circle bank error   -3.08..  +3.95 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -5.68..  +5.52 deg (band -13..+13), roll rate  -69.3.. +61.7 deg/s | circle bank error   -6.27..  +5.67 deg (band +-15) | flying
## EasyStar, code model with KN_CLP_SCALE=0.52
  EasyStar wind 0 seed 1: engaged 1 | level bank   -0.13..  +0.12 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   +0.17..  +0.81 deg (band +-5) | flying
  EasyStar wind 2 seed 1: engaged 1 | level bank   -0.97..  +1.38 deg (band -9..+9), roll rate   -8.7..  +7.0 deg/s | circle bank error   -0.93..  +1.61 deg (band +-10) | flying
  EasyStar wind 4 seed 1: engaged 1 | level bank   -2.20..  +3.00 deg (band -13..+13), roll rate  -18.7.. +13.1 deg/s | circle bank error   -2.45..  +3.04 deg (band +-15) | flying
```

```
## lattice-coupled wing, 50 cm rudder_per_roll = 0.25
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.01 deg (band -5..+5), roll rate   -0.3..  +0.2 deg/s | circle bank error  -33.04.. +53.08 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank  -31.00.. +77.49 deg (band -9..+9), roll rate -481.7..+486.4 deg/s | circle bank error  -23.75.. +57.75 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -80.78.. +37.45 deg (band -13..+13), roll rate -532.2..+513.4 deg/s | circle bank error  -80.18.. +63.38 deg (band +-15) | flying
## lattice-coupled wing, 50 cm rudder_per_roll = 0.20
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   +0.60..  +1.21 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -9.34..  +8.37 deg (band -9..+9), roll rate -119.8..+121.1 deg/s | circle bank error   -4.98..  +5.69 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -22.78.. +22.04 deg (band -13..+13), roll rate -250.5..+293.7 deg/s | circle bank error  -10.96.. +10.24 deg (band +-15) | flying
## lattice-coupled wing, 50 cm rudder_per_roll = 0.15
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   -0.12..  +0.40 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -5.25..  +5.41 deg (band -9..+9), roll rate  -77.3.. +64.7 deg/s | circle bank error   -5.32..  +4.05 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -10.23..  +9.94 deg (band -13..+13), roll rate -139.3..+129.8 deg/s | circle bank error  -11.31..  +6.29 deg (band +-15) | flying
## lattice-coupled wing, 50 cm rudder_per_roll = 0.125
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   -1.38..  -0.78 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -4.66..  +4.70 deg (band -9..+9), roll rate  -65.2.. +56.9 deg/s | circle bank error   -6.47..  +2.85 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -9.26..  +8.99 deg (band -13..+13), roll rate -126.3..+112.6 deg/s | circle bank error  -12.17..  +5.38 deg (band +-15) | flying
## lattice-coupled wing, 50 cm rudder_per_roll = 0.10
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  -0.02 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   -2.83..  -2.28 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -4.75..  +4.27 deg (band -9..+9), roll rate  -57.1.. +50.9 deg/s | circle bank error   -7.29..  +0.98 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -8.52..  +8.74 deg (band -13..+13), roll rate -114.9..+102.7 deg/s | circle bank error  -11.14..  +5.94 deg (band +-15) | flying
## model as it stands, 50 cm rudder_per_roll = 0.30
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.28..  +0.00 deg (band -5..+5), roll rate   -0.2..  +0.1 deg/s | circle bank error   +0.37..  +0.89 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -3.79..  +3.41 deg (band -9..+9), roll rate  -55.8.. +43.6 deg/s | circle bank error   -3.10..  +3.64 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank   -7.31..  +6.61 deg (band -13..+13), roll rate  -95.4.. +90.3 deg/s | circle bank error   -6.43..  +6.53 deg (band +-15) | flying
## model as it stands, 50 cm rudder_per_roll = 0.40
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  +0.03 deg (band -5..+5), roll rate   -0.2..  +0.2 deg/s | circle bank error   +0.36..  +0.90 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank   -5.86..  +4.59 deg (band -9..+9), roll rate  -70.3.. +69.3 deg/s | circle bank error   -3.76..  +4.22 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -10.92.. +10.70 deg (band -13..+13), roll rate -134.0..+138.7 deg/s | circle bank error   -6.95..  +7.31 deg (band +-15) | flying
## model as it stands, 50 cm rudder_per_roll = 0.50
  50 cm    wind 0 seed 1: engaged 1 | level bank   -0.29..  +0.05 deg (band -5..+5), roll rate   -0.2..  +0.3 deg/s | circle bank error   +0.06..  +1.24 deg (band +-5) | flying
  50 cm    wind 2 seed 1: engaged 1 | level bank  -12.95.. +12.34 deg (band -9..+9), roll rate -165.6..+159.2 deg/s | circle bank error   -9.62.. +10.96 deg (band +-10) | flying
  50 cm    wind 4 seed 1: engaged 1 | level bank  -19.28.. +31.21 deg (band -13..+13), roll rate -223.8..+239.5 deg/s | circle bank error  -16.77.. +22.32 deg (band +-15) | flying
```

### 6.12 p12_stall: held up elevator and flare

Up elevator held from the trimmed glide: ranges between 10 and 40 s. Flare: elevator stepped up at 1.0 m height, state when the centre of gravity reaches the ground. Three blocks: model as it stands; 12° stall blend; 12° blend with shifted lift limit and a stall pitching moment. `p12_stall_lattice.out`: lattice-coupled wing with the coded 3° blend. `var_polar/`: whole-aircraft lift curves of these variants (`p01_polar` built with `-DVARIANT`).

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p12_stall.c -lm -o p12_stall
(./p12_stall; KN_STALL_WIDTH_DEG=12 ./p12_stall; KN_STALL_WIDTH_DEG=12 KN_FLAP_CLMAX=0.6 KN_CM_STALL=0.15 ./p12_stall) > p12_stall.out
env $L ./p12_stall | grep -E "held|flare  \+4|flare  \+6|flare \+10" > p12_stall_lattice.out
```

```
## model as it stands
  50 cm    elevator  +3.0 deg held: V 3.93..8.69 m/s, alpha_body 2.3..7.3 deg, pitch -42.1..+28.0 deg, sink -2.09..4.84, mean sink 1.22 m/s
  50 cm    elevator  +5.0 deg held: V 4.39..8.09 m/s, alpha_body 3.4..6.9 deg, pitch -37.7..+27.3 deg, sink -1.91..4.42, mean sink 1.26 m/s
  50 cm    elevator +10.0 deg held: V 8.65..8.71 m/s, alpha_body 4.8..6.5 deg, pitch -19.5..-13.5 deg, sink 2.82..3.44, mean sink 3.16 m/s
  50 cm    elevator +25.0 deg held: V 5.92..5.92 m/s, alpha_body 16.5..16.5 deg, pitch -6.9..-6.8 deg, sink 2.35..2.35, mean sink 2.35 m/s
  EasyStar elevator  +3.0 deg held: V 4.12..14.22 m/s, alpha_body -0.5..10.3 deg, pitch -62.1..+42.7 deg, sink -5.28..8.90, mean sink 1.43 m/s
  EasyStar elevator  +5.0 deg held: V 3.29..13.63 m/s, alpha_body -0.6..19.5 deg, pitch -68.1..+52.2 deg, sink -5.77..9.32, mean sink 1.62 m/s
  EasyStar elevator +10.0 deg held: V 7.38..11.60 m/s, alpha_body 2.1..6.7 deg, pitch -37.8..+29.3 deg, sink -3.34..6.37, mean sink 1.75 m/s
  EasyStar elevator +25.0 deg held: V 8.13..8.21 m/s, alpha_body 15.2..15.3 deg, pitch -4.9..-4.4 deg, sink 2.76..2.83, mean sink 2.78 m/s
  50 cm    flare  +2.0 deg from 1.0 m: ground after 1.81 s and 9.4 m, sink 1.92 m/s, speed 5.25 m/s, pitch -15.1 deg (least sink on the way 0.12 m/s at 0.92 s; glide sink 0.86)
  50 cm    flare  +4.0 deg from 1.0 m: ground after 1.39 s and 7.2 m, sink 2.59 m/s, speed 5.71 m/s, pitch -21.0 deg (least sink on the way -0.09 m/s at 0.55 s; glide sink 0.86)
  50 cm    flare  +6.0 deg from 1.0 m: ground after 1.04 s and 5.7 m, sink 2.57 m/s, speed 5.98 m/s, pitch -19.5 deg (least sink on the way 0.30 m/s at 0.44 s; glide sink 0.86)
  50 cm    flare +10.0 deg from 1.0 m: ground after 0.79 s and 4.5 m, sink 2.09 m/s, speed 6.07 m/s, pitch -13.2 deg (least sink on the way 0.76 m/s at 0.08 s; glide sink 0.86)
  50 cm    flare +15.0 deg from 1.0 m: ground after 0.62 s and 3.5 m, sink 2.58 m/s, speed 6.17 m/s, pitch -14.7 deg (least sink on the way 0.82 m/s at 0.05 s; glide sink 0.86)
  50 cm    flare +25.0 deg from 1.0 m: ground after 0.78 s and 4.0 m, sink 1.94 m/s, speed 5.14 m/s, pitch -4.3 deg (least sink on the way 0.86 m/s at 0.00 s; glide sink 0.86)
  EasyStar flare  +2.0 deg from 1.0 m: ground after 2.58 s and 18.5 m, sink 2.32 m/s, speed 7.01 m/s, pitch -16.1 deg (least sink on the way -0.28 m/s at 1.43 s; glide sink 0.83)
  EasyStar flare  +4.0 deg from 1.0 m: ground after 2.17 s and 15.3 m, sink 1.57 m/s, speed 7.26 m/s, pitch -7.2 deg (least sink on the way -0.92 m/s at 1.04 s; glide sink 0.83)
  EasyStar flare  +6.0 deg from 1.0 m: ground after 1.84 s and 13.4 m, sink 2.16 m/s, speed 7.37 m/s, pitch -13.7 deg (least sink on the way -0.83 m/s at 0.64 s; glide sink 0.83)
  EasyStar flare +10.0 deg from 1.0 m: ground after 1.15 s and 9.0 m, sink 1.51 m/s, speed 7.66 m/s, pitch -2.2 deg (least sink on the way 0.31 m/s at 0.24 s; glide sink 0.83)
  EasyStar flare +15.0 deg from 1.0 m: ground after 0.82 s and 6.4 m, sink 2.42 m/s, speed 7.84 m/s, pitch -8.2 deg (least sink on the way 0.58 m/s at 0.16 s; glide sink 0.83)
  EasyStar flare +25.0 deg from 1.0 m: ground after 0.98 s and 7.1 m, sink 1.84 m/s, speed 6.67 m/s, pitch +1.7 deg (least sink on the way 0.71 m/s at 0.40 s; glide sink 0.83)
## KN_STALL_WIDTH_DEG=12 (gentle stall)
  50 cm    elevator  +3.0 deg held: V 5.09..5.42 m/s, alpha_body 6.1..6.6 deg, pitch -4.9..+1.2 deg, sink 0.52..1.07, mean sink 0.79 m/s
  50 cm    elevator  +5.0 deg held: V 5.54..5.74 m/s, alpha_body 6.2..6.4 deg, pitch -4.4..-0.1 deg, sink 0.75..1.15, mean sink 0.95 m/s
  50 cm    elevator +10.0 deg held: V 7.32..7.34 m/s, alpha_body 6.5..6.6 deg, pitch -8.8..-8.4 deg, sink 1.96..2.00, mean sink 1.99 m/s
  50 cm    elevator +25.0 deg held: V 5.73..9.82 m/s, alpha_body 12.8..16.9 deg, pitch -88.3..-3.6 deg, sink 2.01..9.29, mean sink 8.33 m/s
  EasyStar elevator  +3.0 deg held: V 6.57..7.92 m/s, alpha_body 3.6..6.2 deg, pitch -6.2..+3.6 deg, sink 0.27..1.39, mean sink 0.79 m/s
  EasyStar elevator  +5.0 deg held: V 6.61..10.26 m/s, alpha_body 2.4..5.5 deg, pitch -23.1..+15.7 deg, sink -1.34..3.75, mean sink 1.11 m/s
  EasyStar elevator +10.0 deg held: V 6.29..11.34 m/s, alpha_body 3.3..6.1 deg, pitch -43.4..+33.3 deg, sink -3.39..6.50, mean sink 1.64 m/s
  EasyStar elevator +25.0 deg held: V 7.67..14.92 m/s, alpha_body 9.9..15.9 deg, pitch -73.1..+0.4 deg, sink 2.06..13.01, mean sink 10.93 m/s
  50 cm    flare  +2.0 deg from 1.0 m: ground after 1.99 s and 10.3 m, sink 1.11 m/s, speed 5.00 m/s, pitch -6.2 deg (least sink on the way 0.12 m/s at 0.92 s; glide sink 0.86)
  50 cm    flare  +4.0 deg from 1.0 m: ground after 1.80 s and 9.1 m, sink 1.32 m/s, speed 5.27 m/s, pitch -7.5 deg (least sink on the way -0.17 m/s at 0.60 s; glide sink 0.86)
  50 cm    flare  +6.0 deg from 1.0 m: ground after 1.71 s and 8.8 m, sink 1.32 m/s, speed 5.30 m/s, pitch -6.5 deg (least sink on the way -0.03 m/s at 0.55 s; glide sink 0.86)
  50 cm    flare +10.0 deg from 1.0 m: ground after 1.51 s and 8.0 m, sink 1.25 m/s, speed 5.33 m/s, pitch -3.8 deg (least sink on the way 0.31 m/s at 0.50 s; glide sink 0.86)
  50 cm    flare +15.0 deg from 1.0 m: ground after 1.17 s and 6.4 m, sink 1.28 m/s, speed 5.46 m/s, pitch -1.5 deg (least sink on the way 0.65 m/s at 0.31 s; glide sink 0.86)
  50 cm    flare +25.0 deg from 1.0 m: ground after 0.85 s and 4.4 m, sink 1.92 m/s, speed 5.07 m/s, pitch -4.2 deg (least sink on the way 0.77 m/s at 0.14 s; glide sink 0.86)
  EasyStar flare  +2.0 deg from 1.0 m: ground after 3.07 s and 21.5 m, sink 1.31 m/s, speed 6.63 m/s, pitch -6.0 deg (least sink on the way -0.28 m/s at 1.43 s; glide sink 0.83)
  EasyStar flare  +4.0 deg from 1.0 m: ground after 2.65 s and 17.9 m, sink 1.63 m/s, speed 7.04 m/s, pitch -7.8 deg (least sink on the way -0.93 m/s at 1.08 s; glide sink 0.83)
  EasyStar flare  +6.0 deg from 1.0 m: ground after 2.44 s and 16.4 m, sink 1.77 m/s, speed 7.17 m/s, pitch -8.0 deg (least sink on the way -1.09 m/s at 0.82 s; glide sink 0.83)
  EasyStar flare +10.0 deg from 1.0 m: ground after 2.21 s and 15.4 m, sink 1.85 m/s, speed 7.13 m/s, pitch -6.9 deg (least sink on the way -0.60 m/s at 0.78 s; glide sink 0.83)
  EasyStar flare +15.0 deg from 1.0 m: ground after 1.75 s and 12.7 m, sink 1.55 m/s, speed 7.04 m/s, pitch -1.5 deg (least sink on the way 0.11 m/s at 0.60 s; glide sink 0.83)
  EasyStar flare +25.0 deg from 1.0 m: ground after 1.11 s and 7.8 m, sink 2.02 m/s, speed 6.42 m/s, pitch -0.1 deg (least sink on the way 0.36 m/s at 0.40 s; glide sink 0.83)
## KN_STALL_WIDTH_DEG=12 KN_FLAP_CLMAX=0.6 KN_CM_STALL=0.15
  50 cm    elevator  +3.0 deg held: V 5.16..5.31 m/s, alpha_body 6.3..6.5 deg, pitch -3.3..-0.5 deg, sink 0.66..0.92, mean sink 0.79 m/s
  50 cm    elevator  +5.0 deg held: V 5.55..5.71 m/s, alpha_body 6.2..6.3 deg, pitch -3.8..-0.7 deg, sink 0.79..1.08, mean sink 0.94 m/s
  50 cm    elevator +10.0 deg held: V 7.21..7.24 m/s, alpha_body 6.5..6.5 deg, pitch -8.5..-8.1 deg, sink 1.88..1.93, mean sink 1.91 m/s
  50 cm    elevator +25.0 deg held: V 10.42..10.46 m/s, alpha_body 12.7..12.8 deg, pitch -68.4..-65.8 deg, sink 9.72..9.87, mean sink 9.81 m/s
  EasyStar elevator  +3.0 deg held: V 6.56..7.71 m/s, alpha_body 3.9..6.2 deg, pitch -5.3..+3.4 deg, sink 0.32..1.29, mean sink 0.78 m/s
  EasyStar elevator  +5.0 deg held: V 6.93..9.15 m/s, alpha_body 3.1..5.4 deg, pitch -13.2..+9.3 deg, sink -0.40..2.44, mean sink 1.01 m/s
  EasyStar elevator +10.0 deg held: V 7.18..10.73 m/s, alpha_body 4.0..5.7 deg, pitch -30.3..+23.4 deg, sink -2.19..5.10, mean sink 1.52 m/s
  EasyStar elevator +25.0 deg held: V 14.97..16.22 m/s, alpha_body 10.0..10.2 deg, pitch -58.7..-47.3 deg, sink 12.15..13.77, mean sink 13.57 m/s
  50 cm    flare  +2.0 deg from 1.0 m: ground after 1.99 s and 10.3 m, sink 1.11 m/s, speed 5.00 m/s, pitch -6.3 deg (least sink on the way 0.12 m/s at 0.92 s; glide sink 0.86)
  50 cm    flare  +4.0 deg from 1.0 m: ground after 1.81 s and 9.2 m, sink 1.31 m/s, speed 5.26 m/s, pitch -7.5 deg (least sink on the way -0.17 m/s at 0.61 s; glide sink 0.86)
  50 cm    flare  +6.0 deg from 1.0 m: ground after 1.73 s and 8.9 m, sink 1.31 m/s, speed 5.30 m/s, pitch -6.7 deg (least sink on the way -0.05 m/s at 0.55 s; glide sink 0.86)
  50 cm    flare +10.0 deg from 1.0 m: ground after 1.54 s and 8.2 m, sink 1.24 m/s, speed 5.33 m/s, pitch -4.3 deg (least sink on the way 0.27 m/s at 0.52 s; glide sink 0.86)
  50 cm    flare +15.0 deg from 1.0 m: ground after 1.22 s and 6.7 m, sink 1.20 m/s, speed 5.48 m/s, pitch -1.6 deg (least sink on the way 0.63 m/s at 0.35 s; glide sink 0.86)
  50 cm    flare +25.0 deg from 1.0 m: ground after 0.83 s and 4.5 m, sink 1.82 m/s, speed 5.48 m/s, pitch -4.0 deg (least sink on the way 0.80 m/s at 0.11 s; glide sink 0.86)
  EasyStar flare  +2.0 deg from 1.0 m: ground after 3.09 s and 21.6 m, sink 1.30 m/s, speed 6.61 m/s, pitch -5.9 deg (least sink on the way -0.28 m/s at 1.43 s; glide sink 0.83)
  EasyStar flare  +4.0 deg from 1.0 m: ground after 2.69 s and 18.2 m, sink 1.59 m/s, speed 7.02 m/s, pitch -7.4 deg (least sink on the way -0.93 m/s at 1.08 s; glide sink 0.83)
  EasyStar flare  +6.0 deg from 1.0 m: ground after 2.49 s and 16.7 m, sink 1.74 m/s, speed 7.17 m/s, pitch -8.0 deg (least sink on the way -1.10 m/s at 0.83 s; glide sink 0.83)
  EasyStar flare +10.0 deg from 1.0 m: ground after 2.30 s and 15.8 m, sink 1.80 m/s, speed 7.15 m/s, pitch -6.9 deg (least sink on the way -0.72 m/s at 0.78 s; glide sink 0.83)
  EasyStar flare +15.0 deg from 1.0 m: ground after 1.93 s and 14.0 m, sink 1.57 m/s, speed 7.07 m/s, pitch -3.0 deg (least sink on the way -0.10 m/s at 0.73 s; glide sink 0.83)
  EasyStar flare +25.0 deg from 1.0 m: ground after 1.07 s and 7.8 m, sink 1.75 m/s, speed 7.11 m/s, pitch +0.3 deg (least sink on the way 0.48 m/s at 0.33 s; glide sink 0.83)
```

```
## lattice-coupled wing, stall blend 3 deg as in the code
  50 cm    elevator  +3.0 deg held: V 5.14..5.15 m/s, alpha_body 7.9..7.9 deg, pitch -0.8..-0.5 deg, sink 0.76..0.78, mean sink 0.77 m/s
  50 cm    elevator  +5.0 deg held: V 5.26..5.27 m/s, alpha_body 8.6..8.6 deg, pitch -0.4..-0.2 deg, sink 0.81..0.82, mean sink 0.82 m/s
  50 cm    elevator +10.0 deg held: V 5.99..6.09 m/s, alpha_body 9.2..9.3 deg, pitch -2.9..-1.1 deg, sink 1.12..1.30, mean sink 1.21 m/s
  50 cm    elevator +25.0 deg held: V 5.61..5.61 m/s, alpha_body 18.2..18.2 deg, pitch -3.5..-3.5 deg, sink 2.07..2.07, mean sink 2.07 m/s
  EasyStar elevator  +3.0 deg held: V 6.49..6.96 m/s, alpha_body 6.1..7.1 deg, pitch -1.7..+2.8 deg, sink 0.46..0.97, mean sink 0.69 m/s
  EasyStar elevator  +5.0 deg held: V 6.72..6.76 m/s, alpha_body 7.2..7.9 deg, pitch +0.9..+2.1 deg, sink 0.66..0.77, mean sink 0.71 m/s
  EasyStar elevator +10.0 deg held: V 7.27..8.24 m/s, alpha_body 5.6..11.4 deg, pitch -3.2..+4.5 deg, sink 0.69..1.84, mean sink 1.15 m/s
  EasyStar elevator +25.0 deg held: V 7.59..7.67 m/s, alpha_body 16.5..16.6 deg, pitch -1.5..-0.6 deg, sink 2.24..2.35, mean sink 2.28 m/s
  50 cm    flare  +4.0 deg from 1.0 m: ground after 1.74 s and 8.9 m, sink 1.31 m/s, speed 5.26 m/s, pitch -6.3 deg (least sink on the way -0.06 m/s at 0.63 s; glide sink 0.87)
  50 cm    flare  +6.0 deg from 1.0 m: ground after 1.58 s and 8.3 m, sink 1.33 m/s, speed 5.35 m/s, pitch -5.6 deg (least sink on the way 0.10 m/s at 0.52 s; glide sink 0.87)
  50 cm    flare +10.0 deg from 1.0 m: ground after 1.11 s and 6.2 m, sink 1.24 m/s, speed 5.62 m/s, pitch -2.6 deg (least sink on the way 0.71 m/s at 0.29 s; glide sink 0.87)
  EasyStar flare  +4.0 deg from 1.0 m: ground after 2.55 s and 17.6 m, sink 1.48 m/s, speed 6.99 m/s, pitch -5.8 deg (least sink on the way -0.80 m/s at 1.16 s; glide sink 0.84)
  EasyStar flare  +6.0 deg from 1.0 m: ground after 2.28 s and 15.7 m, sink 1.71 m/s, speed 7.14 m/s, pitch -7.2 deg (least sink on the way -1.07 m/s at 0.84 s; glide sink 0.84)
  EasyStar flare +10.0 deg from 1.0 m: ground after 1.83 s and 13.3 m, sink 1.76 m/s, speed 7.08 m/s, pitch -4.0 deg (least sink on the way -0.24 m/s at 0.85 s; glide sink 0.84)
```

Whole-aircraft lift (and pitching moment) against body angle of attack at trim speed: code | lattice-coupled wing | code with 12° blend, and the drop within 4° after the first peak:

```
50cm
    0.0   0.410 (+0.040) |  0.348 (+0.066) |  0.410 (+0.040)
    2.0   0.569 (+0.016) |  0.494 (+0.037) |  0.569 (+0.016)
    4.0   0.728 (-0.009) |  0.640 (+0.006) |  0.728 (-0.009)
    5.0   0.808 (-0.022) |  0.713 (-0.009) |  0.808 (-0.022)
    6.0   0.887 (-0.035) |  0.786 (-0.025) |  0.887 (-0.035)
    7.0   0.876 (-0.086) |  0.859 (-0.041) |  0.926 (-0.065)
    8.0   0.736 (-0.189) |  0.906 (-0.067) |  0.903 (-0.121)
    9.0   0.615 (-0.281) |  0.865 (-0.129) |  0.885 (-0.174)
   10.0   0.560 (-0.345) |  0.803 (-0.200) |  0.872 (-0.225)
   11.0   0.606 (-0.370) |  0.751 (-0.266) |  0.864 (-0.273)
   12.0   0.650 (-0.396) |  0.759 (-0.308) |  0.860 (-0.319)
   13.0   0.695 (-0.421) |  0.766 (-0.348) |  0.860 (-0.362)
   14.0   0.738 (-0.446) |  0.788 (-0.383) |  0.865 (-0.403)
   16.0   0.767 (-0.371) |  0.838 (-0.448) |  0.868 (-0.438)
   18.0   0.796 (-0.313) |  0.861 (-0.377) |  0.861 (-0.411)
   20.0   0.859 (-0.334) |  0.890 (-0.323) |  0.893 (-0.396)
   25.0   0.933 (-0.415) |  0.953 (-0.400) |  0.939 (-0.415)
   30.0   0.950 (-0.477) |  0.950 (-0.470) |  0.950 (-0.477)
   code: first peak 0.926 at 6.5 deg; lowest within 4 deg after it 0.560 (-39%)
   lattice: first peak 0.906 at 8.0 deg; lowest within 4 deg after it 0.748 (-18%)
   12 deg blend: first peak 0.927 at 6.5 deg; lowest within 4 deg after it 0.867 (-6%)
easystar
    0.0   0.487 (+0.018) |  0.437 (+0.030) |  0.487 (+0.018)
    2.0   0.666 (-0.002) |  0.603 (+0.007) |  0.666 (-0.002)
    4.0   0.845 (-0.023) |  0.769 (-0.018) |  0.845 (-0.023)
    5.0   0.935 (-0.034) |  0.852 (-0.031) |  0.935 (-0.034)
    6.0   0.993 (-0.054) |  0.935 (-0.043) |  1.010 (-0.049)
    7.0   0.802 (-0.144) |  1.010 (-0.059) |  0.971 (-0.097)
    8.0   0.633 (-0.225) |  0.952 (-0.112) |  0.938 (-0.143)
    9.0   0.503 (-0.292) |  0.847 (-0.178) |  0.910 (-0.187)
   10.0   0.547 (-0.314) |  0.756 (-0.239) |  0.887 (-0.229)
   11.0   0.591 (-0.335) |  0.731 (-0.280) |  0.870 (-0.268)
   12.0   0.634 (-0.357) |  0.729 (-0.314) |  0.858 (-0.306)
   13.0   0.663 (-0.340) |  0.745 (-0.343) |  0.850 (-0.341)
   14.0   0.681 (-0.300) |  0.760 (-0.356) |  0.839 (-0.351)
   16.0   0.722 (-0.242) |  0.800 (-0.280) |  0.814 (-0.327)
   18.0   0.789 (-0.260) |  0.853 (-0.250) |  0.812 (-0.311)
   20.0   0.854 (-0.281) |  0.896 (-0.273) |  0.868 (-0.306)
   25.0   0.915 (-0.345) |  0.911 (-0.332) |  0.915 (-0.342)
   30.0   0.919 (-0.371) |  0.919 (-0.366) |  0.919 (-0.371)
   code: first peak 0.993 at 6.0 deg; lowest within 4 deg after it 0.503 (-49%)
   lattice: first peak 1.010 at 7.0 deg; lowest within 4 deg after it 0.731 (-28%)
   12 deg blend: first peak 1.010 at 6.0 deg; lowest within 4 deg after it 0.887 (-12%)
```

### 6.13 p13_sensitivity: how far the guessed parameters move the headline numbers

Model as it stands; only the configuration changes, over the ranges `sizing/sizing.py` itself gives or a plain percentage.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. p13_sensitivity.c -lm -o p13_sensitivity && ./p13_sensitivity > p13_sensitivity.out
```

```
50 cm glider (cruise 6.4 m/s)
  as it stands                       trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.070  SM 0.1568  level thr 0.312  level P   3.14 W  climb  2.27 m/s
  wing profile drag 0.022            trim V  5.934  sink  0.805  L/D  7.30  Vmin 5.077  SM 0.1567  level thr 0.290  level P   3.00 W  climb  2.32 m/s
  wing profile drag 0.035            trim V  5.870  sink  0.912  L/D  6.36  Vmin 5.068  SM 0.1570  level thr 0.338  level P   3.31 W  climb  2.21 m/s
  body drag area 0.012 S             trim V  5.907  sink  0.821  L/D  7.12  Vmin 5.071  SM 0.1568  level thr 0.297  level P   3.05 W  climb  2.30 m/s
  body drag area 0.020 S             trim V  5.902  sink  0.889  L/D  6.56  Vmin 5.068  SM 0.1568  level thr 0.326  level P   3.24 W  climb  2.24 m/s
  max_lift -15%                      trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.513  SM 0.1568  level thr 0.312  level P   3.14 W  climb  2.27 m/s
  max_lift +15%                      trim V  5.905  sink  0.855  L/D  6.83  Vmin 4.722  SM 0.1568  level thr 0.312  level P   3.14 W  climb  2.27 m/s
  CG 5% chord forward                trim V  6.855  sink  1.075  L/D  6.30  Vmin 5.130  SM 0.1971  level thr 0.318  level P   3.18 W  climb  2.06 m/s
  CG 5% chord aft                    trim V  5.029  sink  0.720  L/D  6.91  Vmin 5.029  SM -1.5595  level thr 0.307  level P   3.11 W  climb  2.23 m/s
  tail incidence -0.5 deg            trim V  5.469  sink  0.787  L/D  6.88  Vmin 5.070  SM 0.1610  level thr 0.312  level P   3.14 W  climb  2.27 m/s
  tail incidence +0.5 deg            trim V  6.486  sink  0.971  L/D  6.61  Vmin 5.069  SM 0.1524  level thr 0.312  level P   3.14 W  climb  2.18 m/s
  tail area -20%                     trim V  6.173  sink  0.893  L/D  6.84  Vmin 5.073  SM 0.1180  level thr 0.307  level P   3.12 W  climb  2.25 m/s
  mass +10%                          trim V  6.197  sink  0.889  L/D  6.90  Vmin 5.317  SM 0.1567  level thr 0.333  level P   3.28 W  climb  1.97 m/s
  static thrust -20%                 trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.070  SM 0.1568  level thr 0.390  level P   3.14 W  climb  1.63 m/s
  static thrust +20%                 trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.070  SM 0.1568  level thr 0.260  level P   3.14 W  climb  2.92 m/s
  zero-thrust speed +35%             trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.070  SM 0.1568  level thr 0.249  level P   3.14 W  climb  2.85 m/s
  drive efficiency x 0.70            trim V  5.905  sink  0.855  L/D  6.83  Vmin 5.070  SM 0.1568  level thr 0.312  level P   3.91 W  climb  2.27 m/s
EasyStar 3 (cruise 8.4 m/s)
  as it stands                       trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.594  SM 0.1136  level thr 0.156  level P  13.78 W  climb  4.58 m/s
  wing profile drag 0.022            trim V  8.197  sink  0.784  L/D 10.40  Vmin 6.593  SM 0.1135  level thr 0.146  level P  12.93 W  climb  4.62 m/s
  wing profile drag 0.035            trim V  8.120  sink  0.880  L/D  9.17  Vmin 6.587  SM 0.1137  level thr 0.167  level P  14.79 W  climb  4.53 m/s
  body drag area 0.012 S             trim V  8.165  sink  0.755  L/D 10.77  Vmin 6.596  SM 0.1136  level thr 0.141  level P  12.48 W  climb  4.62 m/s
  body drag area 0.020 S             trim V  8.160  sink  0.854  L/D  9.50  Vmin 6.593  SM 0.1136  level thr 0.160  level P  14.22 W  climb  4.56 m/s
  max_lift -15%                      trim V  8.161  sink  0.829  L/D  9.79  Vmin 7.160  SM 0.1136  level thr 0.156  level P  13.78 W  climb  4.58 m/s
  max_lift +15%                      trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.141  SM 0.1136  level thr 0.156  level P  13.78 W  climb  4.58 m/s
  CG 5% chord forward                trim V  9.928  sink  1.168  L/D  8.44  Vmin 6.650  SM 0.1522  level thr 0.158  level P  14.00 W  climb  4.79 m/s
  CG 5% chord aft                    trim V  6.566  sink  0.654  L/D  9.99  Vmin 6.566  SM -0.5238  level thr 0.154  level P  13.62 W  climb  3.77 m/s
  tail incidence -0.5 deg            trim V  7.447  sink  0.739  L/D 10.03  Vmin 6.590  SM 0.1188  level thr 0.156  level P  13.78 W  climb  4.29 m/s
  tail incidence +0.5 deg            trim V  9.192  sink  1.001  L/D  9.13  Vmin 6.593  SM 0.1080  level thr 0.156  level P  13.78 W  climb  4.79 m/s
  tail area -20%                     trim V  8.366  sink  0.852  L/D  9.77  Vmin 6.593  SM 0.0751  level thr 0.154  level P  13.66 W  climb  4.64 m/s
  mass +10%                          trim V  8.564  sink  0.863  L/D  9.87  Vmin 6.916  SM 0.1135  level thr 0.166  level P  14.75 W  climb  4.24 m/s
  static thrust -20%                 trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.594  SM 0.1136  level thr 0.194  level P  13.78 W  climb  3.59 m/s
  static thrust +20%                 trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.594  SM 0.1136  level thr 0.130  level P  13.78 W  climb  4.90 m/s
  zero-thrust speed +35%             trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.594  SM 0.1136  level thr 0.134  level P  13.78 W  climb  4.93 m/s
  drive efficiency x 0.70            trim V  8.161  sink  0.829  L/D  9.79  Vmin 6.594  SM 0.1136  level thr 0.156  level P  19.11 W  climb  4.58 m/s
```

### 6.14 p14_modes: modes of the linearised model

Eight-state linearisation about the trimmed glide by central differences on `derivative()`, eigenvalues with numpy. Blocks: as it stands; roll-rate angle × 0.52; lattice-coupled wing; downwash lag.

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p14_modes.c -lm -o p14_modes
./p14_modes | python3 p14_modes.py; KN_CLP_SCALE=0.52 ./p14_modes | python3 p14_modes.py; env $L ./p14_modes | python3 p14_modes.py; KN_DOWNWASH_LAG=1 ./p14_modes | python3 p14_modes.py
```

```
## model as it stands
50cm: glide at V = 5.905 m/s, alpha_body = 3.259 deg
    longitudinal: oscillation: period  0.682 s, damping ratio +0.939, natural frequency  26.75 rad/s
    longitudinal: oscillation: period  4.217 s, damping ratio +0.149, natural frequency   1.51 rad/s
    lateral     : real root  -47.8076 1/s: time constant   0.021 s
    lateral     : oscillation: period  0.613 s, damping ratio +0.261, natural frequency  10.62 rad/s
    lateral     : real root   -0.4373 1/s: time constant   2.287 s
EasyStar: glide at V = 8.161 m/s, alpha_body = 1.811 deg
    longitudinal: oscillation: period  1.067 s, damping ratio +0.830, natural frequency  10.55 rad/s
    longitudinal: oscillation: period  6.488 s, damping ratio +0.105, natural frequency   0.97 rad/s
    lateral     : real root  -32.9226 1/s: time constant   0.030 s
    lateral     : oscillation: period  1.328 s, damping ratio +0.225, natural frequency   4.86 rad/s
    lateral     : real root   -0.0502 1/s: time constant  19.923 s
## KN_CLP_SCALE=0.52
50cm: glide at V = 5.905 m/s, alpha_body = 3.259 deg
    longitudinal: oscillation: period  0.682 s, damping ratio +0.939, natural frequency  26.75 rad/s
    longitudinal: oscillation: period  4.217 s, damping ratio +0.149, natural frequency   1.51 rad/s
    lateral     : real root  -26.3888 1/s: time constant   0.038 s
    lateral     : oscillation: period  0.532 s, damping ratio +0.193, natural frequency  12.03 rad/s
    lateral     : real root   -0.5572 1/s: time constant   1.795 s
EasyStar: glide at V = 8.161 m/s, alpha_body = 1.811 deg
    longitudinal: oscillation: period  1.067 s, damping ratio +0.830, natural frequency  10.55 rad/s
    longitudinal: oscillation: period  6.488 s, damping ratio +0.105, natural frequency   0.97 rad/s
    lateral     : real root  -17.3414 1/s: time constant   0.058 s
    lateral     : oscillation: period  1.160 s, damping ratio +0.194, natural frequency   5.52 rad/s
    lateral     : real root   -0.0343 1/s: time constant  29.151 s
## lattice-coupled wing, retrimmed
50cm: glide at V = 5.906 m/s, alpha_body = 4.399 deg
    longitudinal: oscillation: period  0.533 s, damping ratio +0.901, natural frequency  27.22 rad/s
    longitudinal: oscillation: period  3.846 s, damping ratio +0.143, natural frequency   1.65 rad/s
    lateral     : real root  -26.2473 1/s: time constant   0.038 s
    lateral     : oscillation: period  0.559 s, damping ratio +0.204, natural frequency  11.48 rad/s
    lateral     : real root   -0.5540 1/s: time constant   1.805 s
EasyStar: glide at V = 8.159 m/s, alpha_body = 2.556 deg
    longitudinal: oscillation: period  0.972 s, damping ratio +0.792, natural frequency  10.59 rad/s
    longitudinal: oscillation: period  5.939 s, damping ratio +0.095, natural frequency   1.06 rad/s
    lateral     : real root  -20.0305 1/s: time constant   0.050 s
    lateral     : oscillation: period  1.233 s, damping ratio +0.196, natural frequency   5.20 rad/s
    lateral     : real root   -0.0585 1/s: time constant  17.087 s
## KN_DOWNWASH_LAG=1
50cm: glide at V = 5.863 m/s, alpha_body = 3.389 deg
    longitudinal: real root  -61.0586 1/s: time constant   0.016 s
    longitudinal: real root  -11.6165 1/s: time constant   0.086 s
    longitudinal: oscillation: period  4.165 s, damping ratio +0.172, natural frequency   1.53 rad/s
    lateral     : real root  -47.4777 1/s: time constant   0.021 s
    lateral     : oscillation: period  0.616 s, damping ratio +0.262, natural frequency  10.56 rad/s
    lateral     : real root   -0.4360 1/s: time constant   2.294 s
EasyStar: glide at V = 8.149 m/s, alpha_body = 1.834 deg
    longitudinal: oscillation: period  3.210 s, damping ratio +0.983, natural frequency  10.56 rad/s
    longitudinal: oscillation: period  6.404 s, damping ratio +0.129, natural frequency   0.99 rad/s
    lateral     : real root  -32.8735 1/s: time constant   0.030 s
    lateral     : oscillation: period  1.329 s, damping ratio +0.225, natural frequency   4.85 rad/s
    lateral     : real root   -0.0497 1/s: time constant  20.134 s
```

### 6.15 p17_estimates: hand estimates

Textbook forms written from memory, with the configuration's numbers; assumed dimensions are marked ASSUMED in the output.

```
python3 p17_estimates.py > p17_estimates.out
```

```
1. Strip theory roll damping of a rectangular wing: Clp = -a/6 with a = 2 pi/(1+2/AR)
   50 cm: a = 4.3632, -a/6 = -0.7272; lattice -0.3758; elliptic lifting line -(2pi/8) AR/(AR+4) = -0.4177
   EasyStar: a = 4.8326, -a/6 = -0.8054; lattice -0.4848; elliptic lifting line -(2pi/8) AR/(AR+4) = -0.4908
2. Downwash gradient, DATCOM form 4.44 (KA Klambda KH)^1.19 (from memory, unverified), tail in the wing plane
   50 cm: KA 0.1492, KH 1.000 -> 0.461; lattice 0.421; code 0.586
   EasyStar: KA 0.1118, KH 1.075 -> 0.357; lattice 0.360; code 0.456
3. Fuselage (slender body, Munk) moments. Fuselage volumes ASSUMED: 50 cm 0.40 m x 30 mm, EasyStar 0.90 m x 70 mm, fineness factor 0.9, 60% of the cylinder
   50 cm: volume 170 cm3, dCm/dalpha +0.0505 -> neutral point forward by 1.1% chord; dCn/dbeta -0.0111 = -12% of the model's 0.0943
   EasyStar: volume 2078 cm3, dCm/dalpha +0.0652 -> neutral point forward by 1.3% chord; dCn/dbeta -0.0098 = -14% of the model's 0.0717
4. Propeller slipstream at the tail (momentum theory), 50 cm at 6 m/s, full throttle, 100 mm and 65 mm discs
   D 100 mm: thrust 0.404 N, induced speed at the disc 2.48 m/s, far wake 10.95 m/s, dynamic pressure ratio 3.33, wake diameter 88 mm
   D 65 mm: thrust 0.404 N, induced speed at the disc 4.66 m/s, far wake 15.32 m/s, dynamic pressure ratio 6.52, wake diameter 54 mm
   EasyStar at 7 m/s full throttle: thrust 5.45 N, far wake 20.2 m/s, dynamic pressure ratio 8.30, wake diameter 146 mm
5. Ground effect on induced drag, factor (16h/b)^2/(1+(16h/b)^2); induced share of drag at trim from the model (k CL^2 / CD)
   50 cm: wing 20 cm above ground: induced drag x 0.98, total drag -1% (induced share 0.38)
   50 cm: wing 10 cm above ground: induced drag x 0.91, total drag -3% (induced share 0.38)
   50 cm: wing 5 cm above ground: induced drag x 0.72, total drag -11% (induced share 0.38)
   EasyStar: wing 20 cm above ground: induced drag x 0.85, total drag -6% (induced share 0.36)
   EasyStar: wing 10 cm above ground: induced drag x 0.58, total drag -15% (induced share 0.36)
   EasyStar: wing 5 cm above ground: induced drag x 0.26, total drag -27% (induced share 0.36)
6. Reaction torque of the propeller: Q/T = CP D/(2 pi CT)
   CP 0.04, CT 0.12: Q/T = 0.053 D -> 5.3 mm for 100 mm, 3.4 mm for 65 mm, 9.4 mm for 178 mm
   CP 0.05, CT 0.1: Q/T = 0.080 D -> 8.0 mm for 100 mm, 5.2 mm for 65 mm, 14.2 mm for 178 mm
   CP 0.045, CT 0.07: Q/T = 0.102 D -> 10.2 mm for 100 mm, 6.7 mm for 65 mm, 18.2 mm for 178 mm
   CP 0.04, CT 0.05: Q/T = 0.127 D -> 12.7 mm for 100 mm, 8.3 mm for 65 mm, 22.7 mm for 178 mm
7. Stopped two-blade propeller: drag area = blade area x CD (ASSUMED mean blade chord 12% of D, CD 1.0 broadside to 0.6 at pitch)
   D 100 mm: blade area 10.80 cm2 -> drag area 6.48..10.80 cm2 = CD0 +0.0118..+0.0196 on wing area
   D 65 mm: blade area 4.56 cm2 -> drag area 2.74..4.56 cm2 = CD0 +0.0050..+0.0083 on wing area
   D 178 mm: blade area 34.22 cm2 -> drag area 20.53..34.22 cm2 = CD0 +0.0073..+0.0122 on wing area
8. Plain flap as an angle shift (thin aerofoil theory): tau = 1 - (theta - sin theta)/pi, cos theta = 2 cf/c - 1
   flap chord 0.15 c: tau 0.481; with a viscous factor 0.75: 0.360
   flap chord 0.20 c: tau 0.550; with a viscous factor 0.75: 0.412
   flap chord 0.25 c: tau 0.609; with a viscous factor 0.75: 0.457
   flap chord 0.30 c: tau 0.661; with a viscous factor 0.75: 0.496
   flap chord 0.35 c: tau 0.707; with a viscous factor 0.75: 0.530
   flap chord 0.40 c: tau 0.748; with a viscous factor 0.75: 0.561
9. Battery voltage under load and what it does to thrust (rpm ~ voltage, thrust ~ rpm^2, zero-thrust speed ~ rpm)
   4.2 V per cell: rpm x 1.00, static thrust x 1.00
   3.9 V per cell: rpm x 0.93, static thrust x 0.86
   3.7 V per cell: rpm x 0.88, static thrust x 0.78
   3.5 V per cell: rpm x 0.83, static thrust x 0.69
   3.4 V per cell: rpm x 0.81, static thrust x 0.66
   3.3 V per cell: rpm x 0.79, static thrust x 0.62
10. Air moving with the wing (apparent mass of a flat strip, rho pi (c/2)^2 per unit span; 3-D value lower)
   50 cm: 5.8 g = 7.2% of the mass; in roll 1.21e-04 kg m2 = 32% of Ixx
   EasyStar: 55.2 g = 7.3% of the mass; in roll 8.59e-03 kg m2 = 27% of Ixx
11. Lift lag (Wagner, R. T. Jones fit 1 - 0.165 exp(-0.0455 s) - 0.335 exp(-0.3 s), s in half chords) against the roll mode
   50 cm: after 21 ms (roll time constant) the wing has travelled 2.3 half chords, 2-D lift fraction 0.68
   50 cm: after 38 ms (roll time constant) the wing has travelled 4.1 half chords, 2-D lift fraction 0.76
   EasyStar: after 30 ms (roll time constant) the wing has travelled 2.4 half chords, 2-D lift fraction 0.69
   EasyStar: after 50 ms (roll time constant) the wing has travelled 4.0 half chords, 2-D lift fraction 0.76
12. Flat plate normal force (Hoerner/Lindenburg form, from memory): CL at 45 deg for CD90 = 1.98 (2-D) and finite AR
   AR 4.545: CD90 1.18, CL(45) ~ 0.59, CD(60) ~ 0.88; code: CL 0.80 (clamp), CD(60) 1.43
   AR 6.663: CD90 1.21, CL(45) ~ 0.61, CD(60) ~ 0.91; code: CL 0.80 (clamp), CD(60) 1.43
13. Gyroscopic moment of the propeller, 50 cm: 100 mm propeller ASSUMED 1.0 g with radius of gyration 25 mm, 230 rev/s
   angular momentum 9.03e-04 N m s; at 1 rad/s of pitch rate a yawing moment 0.90 mN m; one degree of elevator gives 3.14 mN m in pitch, one degree of rudder 0.79 mN m in yaw (Cn per rad of rudder 0.0653, p02), so 1.1 deg of rudder
14. Fin 5 cm above the centre of gravity: its share of the dihedral effect = whole aircraft minus wing alone (p02 - p04)
   50 cm: -0.0241 = 9% of Clb
   EasyStar: -0.0078 = 5% of Clb
```

### 6.16 p18_trim_elev and p19_tail_size: trim against elevator, and the tail-size criterion

`p18`: glide speed against fixed down elevator for the model, for downwash × 0.72 and for the lattice-coupled wing (tail incidence reset each time for the same neutral speed). `p19`: for each tail area the incidence is reset for a 5.905 m/s neutral glide; then static margin and speed with 2° and 3° of down elevator (trim solve and 30 s simulation).

```
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p18_trim_elev.c -lm -o p18_trim_elev
(./p18_trim_elev; KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007 ./p18_trim_elev; env $L ./p18_trim_elev) > p18_trim_elev.out
gcc -std=c17 -O2 -Wno-unused-function -I/work/AI-glider/sim/include -I. -DVARIANT p19_tail_size.c -lm -o p19_tail_size
(./p19_tail_size; KN_DOWNWASH_SCALE=0.72 ./p19_tail_size) > p19_tail_size.out
```

```
## model as it stands
  50 cm    neutral 5.905 m/s;  -1.0 deg: 6.56 m/s (sink 0.99);  -2.0 deg: 7.53 m/s (sink 1.25);  -2.5 deg: 8.24 m/s (sink 1.49);  -3.0 deg: 9.22 m/s (sink 1.89);
  EasyStar neutral 8.161 m/s;  -1.0 deg: 9.32 m/s (sink 1.03);  -2.0 deg: 11.35 m/s (sink 1.53);  -2.5 deg: 13.15 m/s (sink 2.15);  -3.0 deg: 16.42 m/s (sink 3.77);
## downwash x 0.72, tail incidence reset for the same neutral speed
  50 cm    neutral 5.905 m/s;  -1.0 deg: 6.31 m/s (sink 0.93);  -2.0 deg: 6.81 m/s (sink 1.05);  -2.5 deg: 7.12 m/s (sink 1.13);  -3.0 deg: 7.48 m/s (sink 1.23);
  EasyStar neutral 8.163 m/s;  -1.0 deg: 8.93 m/s (sink 0.95);  -2.0 deg: 10.00 m/s (sink 1.17);  -2.5 deg: 10.73 m/s (sink 1.35);  -3.0 deg: 11.65 m/s (sink 1.62);
## lattice-coupled wing (retrimmed)
  50 cm    neutral 5.906 m/s;  -1.0 deg: 6.35 m/s (sink 0.96);  -2.0 deg: 6.92 m/s (sink 1.09);  -2.5 deg: 7.27 m/s (sink 1.18);  -3.0 deg: 7.69 m/s (sink 1.31);
  EasyStar neutral 8.159 m/s;  -1.0 deg: 8.99 m/s (sink 0.97);  -2.0 deg: 10.18 m/s (sink 1.22);  -2.5 deg: 11.01 m/s (sink 1.44);  -3.0 deg: 12.12 m/s (sink 1.78);
```

```
## model as it stands
  tail 0.0125 m2 (volume 0.517): incidence +1.40 deg, neutral 5.905 m/s, static margin 0.157 c; -2 deg: 7.53 m/s, -3 deg: 9.22 m/s; flown 30 s with -2 deg: 7.53 m/s at the end, 8.53 at most
  tail 0.0110 m2 (volume 0.455): incidence +1.27 deg, neutral 5.905 m/s, static margin 0.135 c; -2 deg: 7.63 m/s, -3 deg: 9.56 m/s; flown 30 s with -2 deg: 7.63 m/s at the end, 8.69 at most
  tail 0.0100 m2 (volume 0.413): incidence +1.17 deg, neutral 5.905 m/s, static margin 0.120 c; -2 deg: 7.73 m/s, -3 deg: 9.93 m/s; flown 30 s with -2 deg: 7.73 m/s at the end, 8.84 at most
  tail 0.0090 m2 (volume 0.372): incidence +1.04 deg, neutral 5.905 m/s, static margin 0.105 c; -2 deg: 7.87 m/s, -3 deg: 10.51 m/s; flown 30 s with -2 deg: 7.87 m/s at the end, 9.05 at most
  tail 0.0080 m2 (volume 0.331): incidence +0.87 deg, neutral 5.905 m/s, static margin 0.090 c; -2 deg: 8.09 m/s, -3 deg: 11.63 m/s; flown 30 s with -2 deg: 8.10 m/s at the end, 9.37 at most
  tail 0.0070 m2 (volume 0.289): incidence +0.66 deg, neutral 5.905 m/s, static margin 0.074 c; -2 deg: 8.48 m/s, -3 deg: 14.99 m/s; flown 30 s with -2 deg: 8.47 m/s at the end, 9.91 at most
## downwash x 0.72
  tail 0.0125 m2 (volume 0.517): incidence -0.17 deg, neutral 5.905 m/s, static margin 0.228 c; -2 deg: 6.81 m/s, -3 deg: 7.48 m/s; flown 30 s with -2 deg: 6.82 m/s at the end, 7.49 at most
  tail 0.0110 m2 (volume 0.455): incidence -0.30 deg, neutral 5.905 m/s, static margin 0.199 c; -2 deg: 6.84 m/s, -3 deg: 7.54 m/s; flown 30 s with -2 deg: 6.85 m/s at the end, 7.54 at most
  tail 0.0100 m2 (volume 0.413): incidence -0.41 deg, neutral 5.905 m/s, static margin 0.180 c; -2 deg: 6.87 m/s, -3 deg: 7.60 m/s; flown 30 s with -2 deg: 6.87 m/s at the end, 7.58 at most
  tail 0.0090 m2 (volume 0.372): incidence -0.54 deg, neutral 5.905 m/s, static margin 0.160 c; -2 deg: 6.90 m/s, -3 deg: 7.68 m/s; flown 30 s with -2 deg: 6.91 m/s at the end, 7.64 at most
  tail 0.0080 m2 (volume 0.331): incidence -0.70 deg, neutral 5.905 m/s, static margin 0.139 c; -2 deg: 6.95 m/s, -3 deg: 7.78 m/s; flown 30 s with -2 deg: 6.95 m/s at the end, 7.71 at most
  tail 0.0070 m2 (volume 0.289): incidence -0.91 deg, neutral 5.905 m/s, static margin 0.118 c; -2 deg: 7.02 m/s, -3 deg: 7.95 m/s; flown 30 s with -2 deg: 7.02 m/s at the end, 7.82 at most
```

### 6.17 Other things read or run

`python3 /work/AI-glider/sizing/sizing.py` (read only): the sizing table; for "our own 50 cm" optimistic glide ratio 9.3, sink 0.67 m/s, 2.71 W; pessimistic 7.0, 0.89 m/s, 4.06 W; battery-to-thrust efficiency 0.30 to 0.45 times 0.87. Files read: `sim/src/aircraft.c`, `sim/include/sim/aircraft.h`, `sim/include/sim/math3d.h`, `sim/tests/aircraft_test.c`, `simulator/src/flight.cpp`, `simulator/src/flight.h`, `simulator/tests/*.cpp`, `simulator/README.md`, `flight/src/control.c`, `Design/small-glider.md`, `Design/glider-design.md` (first 120 lines), `sizing/sizing.py`. Sources tried and not reached: m-selig.ae.illinois.edu (403), GitHub code search (502).

```
python3 /work/AI-glider/sizing/sizing.py
```


