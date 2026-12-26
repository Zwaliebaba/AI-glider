# Claims for verifier 1: flight model (specialists A and B)

Baseline facts both specialists agree on (check them in passing): the 50 cm glider with neutral controls glides at 5.90 m/s with 0.855 m/s of sink; the EasyStar at 8.16 m/s with 0.829 m/s; wing-at-C_Lmax stall speeds in a steady glide are 5.07 m/s (50 cm, elevator +2.0°) and 6.59 m/s (EasyStar, +2.55°).

## Claim 1 (A1 against B3): lateral wing loads from independent strips. The two specialists agree on direction and disagree on size and on the consequence. Settle it.

- Where: `sim/src/aircraft.c`, `finite_lift_slope()`, `aircraft_init()` (every wing strip gets the whole-wing slope 2π/(1+2/AR)), `derivative()` (each strip's lift depends on its own local angle only).
- Now (both): wing-alone roll damping C_lp ≈ −0.72 (50 cm) and −0.81 (EasyStar); roll time constants 0.021 s and 0.030 s; all strips of a half wing carry the same lift coefficient.
- A says: a vortex-lattice calculation of the same planform with its dihedral break gives C_lp = −0.376 and −0.485, so roll damping is too high by 1.93 (50 cm) and 1.67 (EasyStar), and aileron power by 1.65. The dihedral effect, however, is nearly right: C_lβ −0.248 in the code against −0.210 lattice (50 cm), −0.149 against −0.138 (EasyStar), because strips over-predict the dihedral part and lack the sideslip loading of a flat wing. Consequence: with the lattice-coupled wing the stock `autopilot_test` gives 60 failures, all on the 50 cm glider (bank errors of tens of degrees in circles and in wind); the shipped `rudder_per_roll = 0.25` has a gain margin below 1; about 0.125 to 0.15 would be needed. Scaling only the roll-rate part of the strip angles: pass at 0.8, on the limit at 0.7, fail at 0.6. The 1° fallback (D1) is not touched: 9.7° of bank in the code, 10.8° with the lattice wing.
- B says: Prandtl lifting line for the same planforms gives C_lp = −0.457 and −0.548 and dihedral effect C_lβ = −0.159 and −0.105, so every antisymmetric wing load (roll damping, dihedral effect, aileron power) is too large by the same factor 1/0.63 (50 cm) and 1/0.69 (EasyStar). Consequence: roll time constants 32.5 and 43.9 ms; spiral root of the 50 cm glide −0.437 → −0.319/s; EasyStar glide spiral −0.050 → +0.004/s (neutral); fallback bank at 1° of rudder 9.7° → 13.0° (50 cm) and 15.7° → 22.1° (EasyStar); `autopilot_test` 0 failures; `aircraft_test` 2 failures (both EasyStar bands).
- To settle: the correct ratio for roll damping; whether the dihedral effect shrinks by the same factor as roll damping or much less; and therefore whether the 50 cm glider's bank loop in `autopilot_test` fails with corrected lateral loads. Probes: A's `vlm.py`, `p11_*`, `variant_lattice.out`; B's `p09_lifting_line.py`, `p18_anti_check.py`, `run_variant_tests.sh "B_ANTI=0.63"`.

## Claim 2 (A3 and B1): the stall is far too sharp

- Where: `sim/src/aircraft.c`, `coefficients()`.
- Now: lift is clamp(a(α−α0), ±C_Lmax) blended over the equivalent of 3° into clamp(1.1 sin 2α, ±0.8). Section lift of the 50 cm wing falls from 0.95 to about 0.43–0.45 within 3 to 3.5° past the peak (slope about −10 to −11 per rad); EasyStar from 1.00 to 0.41.
- Reality (both, from memory or from a neural XFoil surrogate, not from opened measurements): thin flat or cambered plates and foam sections at Reynolds numbers of 30 000 to 150 000 keep lift within 10 to 20% of the peak for 5 to 10° past the stall.
- Effect: a stalled wing rolls off with a lateral root of +109/s (50 cm) and +72 to +77/s (EasyStar). An elevator ramp of 5°/s with 0.5° of bank reaches 30° of bank 0.31 s after C_Lmax (50 cm) and 0.43 s (EasyStar). Held up elevator of +3° to +5° does not settle: 50 cm speed 3.9 to 8.7 m/s, pitch −42 to +28°, sink up to 4.8 m/s. Held 12° (50 cm) ends in a spiral at 14.2 m/s with 12.6 m/s of sink. With a 12° blend and a post-stall floor of 0.9·C_Lmax: roll root +5.7/s, 30° of bank after 1.34 s, held 12° gives 2.4 m/s of sink. The wing reaches C_Lmax at 8 to 10% of back stick. No repository test changes verdict with the softer curve.
- Probes: A `p01_polar`, `p12_stall`; B `p04_trim_tables.py`, `p05_stall_straight.py`, `p14_stall_softness.py`, `p15_symmetry.py`.

## Claim 3 (B2): the radio-loss fallback holds only for an exactly symmetric airframe

- Where: `sim/src/aircraft.c` `aircraft_init()` (mirror-image panels, no asymmetry parameter); `simulator/src/flight.cpp` (`fallback_us[rudder] = 1520`); `supervisor/src/supervisor.c` (fixed absolute pulses in fallback, default 1511).
- Now: 1° of fixed rudder gives a steady bank of 9.7° (50 cm) and 15.7° (EasyStar), sink 0.89 and 0.97 m/s.
- Reality: a built foam aircraft has a few tenths of a degree of twist between its wings and a fin that is off by about a degree (guess). The pilot trims it out, but the fallback pulses are absolute, so the trim is lost at radio loss.
- Effect: 50 cm, 0.5° of differential wing incidence: ±14.0° of steady bank at zero rudder; with the 1° of fallback rudder +29.1° (sink 1.26 m/s) or −3.2° (flies away). Fin 1° off: ∓18.7°. EasyStar, 0.5° of twist: 38.1° at zero rudder, 46.5° with fallback and 2.77 m/s of sink; `flight_test` fallback then fails for the EasyStar. The rudder angle at which sink passes 2 m/s moves from 3.4° to 1.6° (50 cm).
- Probes: B `p10_sensitivity.py`, `run_variant_tests.sh` with `B_WARP_DEG=±0.5`, `B_FIN_DEG=±1`.

## Claim 4 (A2): thrust does not fall with battery voltage

- Where: `sim/src/aircraft.c` `thrust()`; battery is an energy counter in `simulator/src/flight.cpp`.
- Now: static thrust 0.75 N and 8 N at any state of charge. Full-throttle hands-off climb 2.27 m/s (50 cm), 4.58 m/s (EasyStar).
- Reality: without a speed governor, rotation speed is proportional to voltage and thrust to its square. A lithium cell falls from 4.2 V to about 3.4–3.5 V under load late in the charge: thrust × 0.66 to 0.69, zero-thrust speed × 0.81 to 0.83.
- Effect: with static thrust × 0.65 and zero-thrust speed × 0.81: 50 cm climb 2.27 → 0.75 m/s, level throttle 0.31 → 0.62; EasyStar 4.58 → 2.30 m/s. `autopilot_test`: 37 failures, all 50 cm in 4 m/s of wind (2 of 5 seeds lose the flight; "stick back climbs" fails in 5 of 15 runs). `flight_test` 1 failure, `aircraft_test` 3.
- A competing result from specialist D, who scaled only the static thrust by 0.65 and left the zero-thrust speed alone: full-throttle climb 1.76 → 1.03 m/s (50 cm) and 3.69 → 2.52 m/s (EasyStar) in the autopilot's climb, and "the autopilot itself does not mind: 1 of 15 flights misses a band". Settle which scaling is physically right (does the zero-thrust speed fall with voltage?) and therefore whether the 50 cm glider loses height hold in 4 m/s of wind at end of charge.
- Probes: A `variant_battlow.out`, `p08_variants`; D `probe_drive.cpp`, `out_drive1.txt`, `out_drive2.txt`.

## Claim 5 (A5, also F10): thrust is proportional to throttle with a fixed zero-thrust speed

- Where: `sim/src/aircraft.c` `thrust()`: T = T0·throttle·(1 − V/V0).
- Reality: a fixed-pitch propeller's thrust goes with rotation speed squared and reaches zero at a fixed advance ratio: T = T0·x·(x − V/V0), x the fraction of full rotation speed, roughly proportional to throttle.
- Effect: level-flight throttle 0.312 at 6.4 m/s (50 cm) and 0.156 at 8.4 m/s (EasyStar) in the code; 0.65 to 0.71 and 0.48 to 0.56 with the propeller law. At 10% throttle and cruise speed the code's propeller still pulls; the real one brakes. The controller's `cruise_throttle` (0.33, 0.16) equals the model's own value. Repository tests: 0 failures with the new law (the throttle integrator absorbs it); rescue height lost 2.5 → 5.0 m (EasyStar).
- Probes: A `p07_prop.c`, `variant_thrustlaw.out`.

## Claim 6 (A4, also F9): downwash at the tail is too strong

- Where: `sim/src/aircraft.c` `derivative()`: ε = 2·C̄_L/(π·AR).
- Now: downwash gradient 0.586 (50 cm) and 0.456 (EasyStar); static margin 0.157 c and 0.114 c.
- Reality: that expression is the far-wake limit behind an elliptic wing. At the tail, 2.3 and 2.7 chords behind the wing, a vortex lattice gives 0.42 and 0.36, and the DATCOM form 0.46 and 0.36.
- Effect: with downwash × 0.72 and the coded 1.4° of tail incidence, the neutral glide is at 7.37 m/s instead of 5.90 (50 cm) and 9.79 instead of 8.16 (EasyStar). The incidence that restores the speed is −0.17° and +0.39°. Static margin then 0.228 c and 0.156 c. "10% of trim takes the EasyStar from 8 to 13 m/s" becomes 8 to about 11.
- Related claim F9: the comment that justifies the tail area ("with less, two degrees of elevator led to a dive") is a trim artefact: with the tail incidence re-solved for the same trim speed there is no dive down to a tail of 0.007 m² (speeds with 2° down elevator: 7.53, 7.73, 7.87, 8.09, 8.48 m/s for 0.0125, 0.010, 0.009, 0.008, 0.007 m²), whereas with the incidence left at 1.4° the speed is 25.8 m/s at 0.007 m².
- Probes: A `vlm.out`, `p08_variants`, `p18_trim_elev`, `p19_tail_size`; F `sweep_tail_a50_U.csv`, `sweep_tail_a50_T.csv`.

## Claim 7 (B5, A7, A8, F5): power-on flight

- Where: `sim/src/aircraft.c` `thrust()`, `derivative()`; `sim/tests/aircraft_test.c` `full_throttle_climbs`.
- Now: thrust acts along the body axis through the centre of gravity, with no moment. The hands-off full-throttle climb reads 2.27 m/s (50 cm) and 4.58 m/s (EasyStar).
- Effect (a): that climb is an unstable equilibrium kept by exact symmetry: spiral root +0.40/s (50 cm, doubles in 1.7 s) and +0.76/s (EasyStar, 0.9 s). From 1° of bank the 50 cm settles at 1.30 m/s of climb and 36.6° of bank; the EasyStar at 0.2 to 0.5 m/s and 53°.
- Effect (b): propeller reaction torque of Q/T = 0.003 m (a quarter of B's estimate of 0.005 to 0.012 m for a 65 mm propeller) makes `aircraft_test` "full-throttle climb rate" read 1.07 m/s against a band of 2 to 4 (50 cm). To climb straight the 50 cm needs 2 to 3° of rudder.
- Effect (c): EasyStar thrust line 0.05 to 0.10 m above the centre of gravity: hands-off full-throttle speed rises to 11.9 to 13.9 m/s where the model gives 6.99 m/s (the sign of the pitch response to power is wrong in the model); elevator to hold 8.4 m/s at full throttle +5° to +11°.
- Probes: B `p02_modes.py`, `p20_misc.py`, `p21_power_effects.py`; A `p09_power_effects`, `p03_fullthrottle`.

## Claim 8 (A9): ailerons reverse near the stall

- Where: `sim/src/aircraft.c` `derivative()` (deflection added to the panel angle) and `coefficients()` (same lift limit whatever the deflection); `flight/src/control.c` (`MAX_AILERON = 0.4`, "More would stall the wing tip whose aileron goes down").
- Effect: EasyStar at 7.0 m/s (1.07 × stall): 6° of aileron gives 38% of the linear rolling moment, zero at 9.3°, reversed from 10° to 14°; a 10° step rolls the wrong way, −10.2° after 0.5 s. `autopilot_test` gives identical numbers with `MAX_AILERON` at 0.4 and at 1.0: no scenario reaches the limit.
- Reality: a plain flap going down raises the section's maximum lift; aileron effectiveness fades near the stall but a reversal at 10° and 1.07 × stall is an artefact.
- Probes: A `p05_controls`, `p06_rollstep`.

## Claim 9 (A6): static thrust assumes a drive better than the project's own range

- Now: 50 cm: 0.75 N static from 9.75 W through a 100 mm disc, a battery-to-wake efficiency of 0.48 against the ideal 4.68 W. `sizing.py` uses 0.30 to 0.45.
- Effect: the final aircraft carries a 65 mm propeller and climbs on "about 3 A from one cell" (11.1 W): 0.45 to 0.61 N static for an efficiency of 0.30 to 0.48; 0.75 N through 65 mm needs 15 to 24 W. Full-throttle climb 2.27 → 1.68, 1.38, 0.98 m/s for static thrust 0.61, 0.54, 0.45 N (the controller's `max_climb` is 1.2).
- Probes: A `p15_prop65`, `p16_climb_vs_thrust`.

## Claim 10 (B7): pitch inertia of the 50 cm glider is probably 1.5 to 2.1 times the model's

- Now: I = (3.8, 3.1, 6.7)·10⁻⁴ kg m².
- Reality: a build-up from the mass budget in `Design/small-glider.md` at assumed positions gives I_yy = 4.5 to 6.7·10⁻⁴ (4 g of tail on a 0.25 m arm alone is 2.5·10⁻⁴).
- Effect: short-period natural frequency 26.7 → 18.3 rad/s; no test verdict changes. A balance shift of ±2.8 mm (2.5% of chord) moves the neutral glide to 5.41 or 6.37 m/s.
- Probes: B `p20_misc.py`, `p23_inertia_modes.py`.

Claims 1 to 6 matter most. If time runs short, give 9 and 10 a quick check only.
