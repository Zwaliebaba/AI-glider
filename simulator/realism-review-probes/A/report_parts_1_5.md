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
