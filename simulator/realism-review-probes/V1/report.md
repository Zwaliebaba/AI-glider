# Verifier 1 return: flight model (claims of specialists A and B)

All probes are my own, written from `sim/src/aircraft.c` and kept in `/work/realism-review/V1/`. The variant model is `aircraft_v.c`, a copy of the repository file with switches read from the environment; with no switch set, all three repository tests reproduce the stock output byte for byte (`id_aircraft.out`, `id_flight.out`, `id_autopilot.out`). I read the specialists' sources only after forming my own view, and only for claims 1, 5 and 8.

Baseline facts, checked in passing (`q01_baseline.py`, `q06_stall.py`): 50 cm neutral glide 5.905 m/s with 0.855 m/s sink; EasyStar 8.161 m/s with 0.829 m/s; wing at C_Lmax in a steady glide at 5.07 m/s with +1.98° of elevator (50 cm) and 6.59 m/s with +2.51° (EasyStar; the claim says +2.55°). All hold.

---

```
Claim:     1 (A1 against B3): lateral wing loads from independent strips
Verdict:   A confirmed with a corrected number. B's "same factor" and "0 failures" are refuted as statements
           about the aircraft; B's arithmetic is correct for B's assumption.
Code:      yes. finite_lift_slope() gives every strip 2π/(1+2/AR); derivative() computes each strip from its
           own angle. Measured whole-aircraft C_lp −0.729 (50 cm), −0.810 (EasyStar); roll time constants
           20.9 and 30.4 ms; C_lβ −0.272 and −0.157 (wing part −0.248 and −0.148).
Number:    Own vortex lattice (v1_vlm.py, 8 chordwise × 24 spanwise per half, dihedral break, forces on
           bound and chordwise segments) and own lifting line.
           Roll damping: lattice −0.373 and −0.482, so the code is too high by 1.95 (50 cm) and 1.67
           (EasyStar). A said 1.93 and 1.67: holds. B's lifting-line values −0.457 and −0.548 reproduce
           exactly (−0.4568, −0.5483), but lifting line overstates antisymmetric loads at aspect ratios
           4.5 to 6.7; the factor is 1/0.51 and 1/0.60, not 1/0.63 and 1/0.69.
           Aileron power (outer half): too high by 1.68 (EasyStar). A said 1.65: holds.
           Dihedral effect, wing: C_lβ = −0.130 − 0.122·C_L (50 cm), −0.092 − 0.071·C_L (EasyStar).
           The dihedral part alone shrinks by 0.526 and 0.624, the same factor as roll damping: that is
           B's result, and B's −0.159/−0.105 reproduce (−0.160/−0.105). But a lifting wing in sideslip
           has a rolling moment proportional to C_L that strips and lifting line both lack. At glide
           C_L (wing about 0.70) the wing's C_lβ is −0.215 against the code's −0.248 (ratio 0.87;
           A said −0.210). Whole aircraft: −0.245 against −0.272 (50 cm), −0.149 against −0.157.
           So the ratio C_lβ/C_lp, which sets the gain of a rudder-to-roll loop, is 1.67 (50 cm) and
           1.57 (EasyStar) times the code's. Under B's assumption it is 1.0.
           Consequence, own variant (lattice coupling of the strips' antisymmetric circulation + the
           C_L-proportional term): stock autopilot_test 77 failures, all 50 cm, no flight lost; with
           the coupling applied to angles 152 failures and 10 of 15 flights lost in 2 and 4 m/s of
           wind. A said 60. Direction and mechanism confirmed, the count depends on implementation.
           Mechanism: a rudder/roll limit cycle at 2.0 to 2.2 Hz growing to full rudder and ±50° of bank.
           Linear gain margin of the bank loop (servo lag 40 ms, 13 ms delay): 1.73 in the code,
           0.85 to 0.91 with the lattice wing, 1.49 to 1.59 under B's uniform factor. With B's own
           lifting-line factor 0.63 plus the C_L term: 0.97 to 1.03, 37 failures. With only half of
           the C_L term: 1.07, 18 failures, bank to 80° in 4 m/s.
           Without the C_L term (B's physics): 0 failures, and aircraft_test 2 failures, both EasyStar
           bands, exactly as B reported. B's roll time constants 32.5/43.9 ms and spiral roots
           −0.319/+0.004 per s also reproduce to the digit.
           Rudder gain with the lattice wing: 0.15 gives 1 failure, 0.125 gives 2, 0.10 gives 2 (bank
           bands in 4 m/s missed by 1 to 3°); angle-coupled variant: 0.20 gives 20, 0.15 and 0.125
           give 1, 0.10 gives 0. A's "about 0.125 to 0.15": holds.
           Roll-rate-only scaling: 0.8 gives 1 failure, 0.7 gives 22, 0.6 gives 60 (A: pass, limit, fail).
           Fallback at 1° of rudder: 9.7° in the code, 10.7° with the lattice wing (A: 10.8°: holds);
           EasyStar 15.7° → 17.4°. B's 13.0° and 22.1° reproduce only without the C_L term. EasyStar
           glide spiral root −0.050 → −0.069 per s, not +0.004.
Reality:   Lattice converged (4×3 against 8×4 panels: C_lp −0.378/−0.373). The C_L term comes from the
           cross-flow acting on the chordwise bound vorticity; my own derivation gives −0.75/AR, the
           lattice adds +0.04 for the skewed wake, total −0.122 (50 cm). The textbook form
           −0.75/AR + 0.05 (Toll and Queijo / DATCOM 5.1.2.1) is from memory, unverified; the derivation
           and the lattice are independent of it. Potential flow only: no body, no Reynolds effects.
           Note the term scales with C_L: at 10 m/s the wing's dihedral effect is 0.64 of the code's.
Material:  yes. Roll time constant 38 and 50 ms against F's p5–p95 of 16–29 and 23–41 ms. It changes a
           test verdict and touches D4 (rudder_per_roll = 0.25) and D6 (holds in 0, 2, 4 m/s) for the
           50 cm glider. The stock loop has a gain margin of only 1.7 on the stock model, less than the
           p95/p5 spread of rudder power alone (85/35.5 rad/s² per rad). D1 is not touched for a
           symmetric airframe, but the rudder angle at which sink passes 2 m/s falls from 3.3° to 2.7°.
           The EasyStar's aileron loop is unaffected (0 failures in every variant).
Harm:      No new measured parameter (matrix and C_L term follow from the planform), and the roll mode
           becomes slower, so no stiffness. autopilot_test then fails until the 50 cm rudder gain is
           roughly halved; with 0.125 to 0.15 the stock model still passes (0 failures). Applying B's
           uniform factor instead would be harmful: tests pass for the wrong reason.
Evidence:  OMP_NUM_THREADS=1 python3 v1_vlm.py 8 4   →  "polyhedral alpha_body=+3  CL=0.600 CLa=3.807
           Clp=-0.3733 Clb=-0.2031", "Clb = -0.1301 + (-0.1217) * CL", "lifting line (a0=2pi): CLa=4.195
           Clp=-0.4568 Clb(dihedral)=-0.1600", EasyStar "Clp=-0.4824", "Clb = -0.0921 + (-0.0713) * CL".
           python3 q02_bankloop.py  →  "50 code V=6.4 ... T=13 ms: GM 1.73 at 14.5 rad/s",
           "50 circ lattice + flat ... GM 0.85 at 13.5 rad/s", "50 circ uniform 0.63 ... GM 1.49".
           V_ANTI=3 V_FLATK=vlm ./v_autopilot_test_gain -v  →  77 failures;  V_ANTI=2 V_FLATK=vlm → 152;
           V_ANTI=4 V_ANTI_F=0.63 → 0;  V_ANTI=3 → 0;  V_ANTI=3 V_FLATK=-0.06 → 18.
           hist_lattice_w2s1.csv: "t=16.0 ... bank -47.7..51.1 ... osc 2.2 Hz rudder -24.6..24.6".
           q04_fallback.out: "50 lattice circ + flat | rud 1: bank 10.7", "es ... bank 17.4".
```

```
Claim:     2 (A3 and B1): the stall is far too sharp
Verdict:   confirmed
Code:      yes. coefficients(): 3° blend from clamp(a(α−α0), ±C_Lmax) into clamp(1.1 sin 2α, ±0.8).
Number:    Own probe q06_stall.py. Section lift 0.950 → 0.429 in 3° (50 cm), 1.000 → 0.407 (EasyStar);
           mean slope −9.9 per rad, steepest −11.9 and −13.3. Roll acceleration per roll rate past the
           peak: +101 per s (50 cm; claim +109) and +70 per s (EasyStar; claim +72 to +77). Elevator
           ramp of 5°/s with 0.5° of bank: 30° of bank 0.30 s after C_Lmax (50 cm), 0.43 s (EasyStar).
           Held +3° to +5°: 3.9–8.7 m/s, pitch −42 to +28°, sink to 4.8 m/s. Held 12°: 14.2 m/s with
           12.6 m/s of sink. Wing at C_Lmax at 7.9% and 10.0% of back stick. With a 12° blend and a
           floor of 0.9·C_Lmax: held 12° gives 2.4 m/s of sink; 30° of bank after 1.26 s (claim 1.34);
           roll root +1.6 per s in my floor (claim +5.7; depends on how the floor is written). All three
           repository tests: 0 failures. The whole autopilot_test output is identical to stock byte
           for byte, so the autopilot never reaches the stall in any scenario; flight_test and
           aircraft_test touch it only marginally (throw distance 18.15 → 18.20 m).
Reality:   Not confirmable from a source here. From memory, unverified: thin plates at these Reynolds
           numbers keep a lift plateau, thicker foam sections lose 10 to 30%. A check of my own: the
           code's lift 3° past the peak (0.43) is below even a fully separated plate at that angle
           (about 0.6 by Hoerner's fit, from memory). A loss of 55% in 3° has no counterpart.
Material:  yes for pilot practice (D13) and for D7 and D11; not covered by F's spread table. No test
           verdict depends on it.
Harm:      Two guessed parameters (blend width, post-stall floor) until a stall is flown in stage 3.
           The softer curve also removes the aileron reversal of claim 8 and nearly all wing drop.
Evidence:  python3 q06_stall.py  →  "50: section peak at 8.47 deg; CL at +0,1,2,3,... 0.950 0.752 0.579
           0.429", "largest roll acceleration per roll rate ... +101.2 1/s", "30 deg of bank 0.3 s later",
           "held +12 deg ... end V 14.2 sink 12.6"; soft: "held +12 deg ... sink 2.4".
           V_BLEND=12 V_FLOOR=0.9: autopilot 0, aircraft 0, flight 0 failures; cmp ap_soft.out
           stock_autopilot.out: identical.
```

```
Claim:     3 (B2): the radio-loss fallback holds only for an exactly symmetric airframe
Verdict:   confirmed
Code:      yes. aircraft_init() builds mirror-image panels; supervisor.c line 202 writes the absolute
           fallback_us (default 1500, 1500, 1511; flight.cpp sets the rudder to 1520).
Number:    Own probe q07_asym.py, strip model: 50 cm with 0.5° of differential incidence ±14.0° at zero
           rudder; with the 1° of fallback rudder +29.1° (sink 1.26) or −3.2°. Fin 1° off: ∓18.7°.
           EasyStar 0.5°: 38.1°, with fallback 46.5° and 2.77 m/s. Sink passes 2 m/s at 3.31° of
           rudder, at 1.59° with the twist. All of B's numbers hold.
           With the lattice wing of claim 1 the twist counts less and the fin more: 50 cm twist ±8.1°
           (with fallback 23.7° or +2.6°), fin 1° ∓21.8° (with fallback 47.7° and 2.31 m/s of sink);
           EasyStar twist 36.6°, with fallback 49.0° and 3.08 m/s. The conclusion stands.
           flight_test: EasyStar fallback fails with ±0.5° of twist and with −1° of fin; the hands-off
           throw of the 50 cm also fails.
Reality:   The size of the asymmetry is a guess, as B says; it can be measured on the built aircraft
           (incidence gauge, glide test). That trim is lost in fallback follows from the code.
Material:  yes. Bank from −3° to +29° against F's symmetric spread of 6.9–14.1° (50 cm). Touches D1,
           and D8 through the throw.
Harm:      One or two asymmetry parameters with unknown sign; tests must then run both signs.
Evidence:  python3 q07_asym.py  →  "warp -0.50 deg: rudder 0: bank 14.0 ... | rudder 1: bank 29.1 V 7.28
           sink 1.26", "fin +1.00 deg: rudder 0: bank -18.7", es "warp -0.50 ... rudder 1: bank 46.5 ...
           sink 2.77", "50: rudder at which sink passes 2 m/s: strip 3.31 deg; strip + warp ... 1.59".
           V_WARP=-0.5 ./v_flight_test → 3 failures ("EasyStar 3: FAIL mean sink 2.298", "and survives").
```

```
Claim:     4 (A2, against D): thrust does not fall with battery voltage
Verdict:   confirmed with a corrected number. A is right on the physics; D's scaling is not.
Code:      yes. thrust() has no voltage; the battery is an energy counter (flight.cpp battery_left()).
Number:    Does the zero-thrust speed fall with voltage? Yes. Thrust is zero at a fixed advance ratio,
           so V0 = J0·D·n, and near zero thrust the motor runs close to its no-load speed, which is
           proportional to voltage. Own motor-and-propeller model (q05_voltage.py: torque Kt(U − n/Kv)/R
           against ρn²D⁵C_Q, static speed 65 to 85% of no-load): for a voltage ratio of 0.80 to 0.86,
           V0 × 0.81 to 0.88 and T0 × 0.68 to 0.80. Static thrust falls less than voltage squared
           because the loaded motor loses less speed at lower voltage. A's pair (0.65, 0.81) is the
           ideal n ∝ U at a ratio of 0.806: the pessimistic corner. Central pair: (0.72, 0.84).
           Own runs:
           A's pair (0.65, 0.81): autopilot_test 37 failures, all 50 cm in 4 m/s; flight_test 1;
           aircraft_test 3; hands-off climb 0.75 and 2.30 m/s. All reproduce A exactly. But the "2 of 5
           flights lost" are lost in the test's scripted climb at 75% throttle before the autopilot is
           engaged (seed 3 is on the ground after 18.5 s, seed 5 reaches 6.5 m in 60 s). Of the three
           that engage, one loses 9.7 m at full throttle, one sags 5.1 m, one holds.
           D's pair (0.65, 1.00): 1 failure, as D reported; but it leaves 38% too much thrust at 7 m/s
           (0.225 N against 0.163 N).
           Central pair (0.72, 0.84): 2 failures (one "stick back climbs", one circle 5.3 m low), no
           flight lost, height held within 2 m at a mean throttle of 0.54 to 0.71; hands-off climb
           1.02 m/s; flight_test 1 failure (14.75 m after 20 s against 15).
           Mild pair (0.80, 0.88): 0 failures.
           Best climb at 7.0 m/s (cruise plus the wind allowance): 1.95 m/s stock, 0.34 (A), 0.61
           (central), 0.88 (D). Level throttle at 6.4 m/s 0.31 → 0.62 (A), 0.53 (central).
           So: at end of charge in 4 m/s of wind the 50 cm glider is on the edge. It loses height hold
           with A's numbers and keeps it with 10% more thrust.
Reality:   Cell voltages (4.2 V fresh, 3.4 to 3.5 V under load late) are from memory, unverified, and
           the state of charge that the model's 0.75 N refers to is not stated anywhere.
Material:  yes. End-of-charge climb of 0.75 to 1.02 m/s is below F's p5 of 1.30 m/s. Touches D6 and D10.
           The verdict in 4 m/s flips inside the uncertainty of the thrust itself.
Harm:      Needs an open-circuit curve, an internal resistance and two static-thrust points, all
           measurable on the bench. Cheaper first step: run autopilot_test once more at T0 × 0.72 and
           V0 × 0.84. The test's own scripted climb at 75% throttle must not be mistaken for the autopilot.
Evidence:  python3 q05_voltage.py  →  "0.75  0.3  0.83 | 0.740  0.844 | 0.689 0.830".
           V_T0S=0.65 V_V0S=0.81 → "50cm 37 fails (4 lost-flight checks)", aircraft 3, flight 1;
           V_T0S=0.65 → 1;  V_T0S=0.72 V_V0S=0.84 → 2;  V_T0S=0.80 V_V0S=0.88 → 0.
           ./q03_hist_gain 0 4 3 75 with A's pair → "# climb took 18.5 s, height 0.1"; seed 4 →
           "climb took 60.0 s, height 16.3 # after 15 s: lowest height 6.6 ... mean throttle 1.000".
```

```
Claim:     5 (A5, F10): thrust proportional to throttle with a fixed zero-thrust speed
Verdict:   confirmed
Code:      yes. thrust(): T0·throttle·max(0, 1 − V/V0).
Number:    Own trim (q08_thrust.py). Level throttle 0.312 at 6.4 m/s and 0.156 at 8.4 m/s in the code;
           0.714 and 0.555 with T0·x·(x − V/V0) and x = throttle, analytically and by trim. A's 0.65–0.71
           and 0.48–0.56 hold. At 10% throttle and cruise speed the code gives +0.038 N and +0.495 N,
           the propeller law −0.029 N and −0.225 N. Thrust per unit of throttle at trim is 1.85 times
           the code's (50 cm). With the propeller law my runs give autopilot_test 2 failures (one 50 cm
           flight in 4 m/s misses the bank band; A reported 0 with a slightly different throttle-to-speed
           map), aircraft_test 0, flight_test 0. Rescue height lost 2.4–2.6 m → 3.6–4.0 m (50 cm) and
           5.4–5.9 m (EasyStar; A said 5.0).
Reality:   Holds by derivation: T = ρn²D⁴C_T(J) with C_T nearly linear in J gives T0·x·(x − V/V0).
           How rotation speed follows the throttle signal is not known for this drive.
Material:  yes for D4 (cruise_throttle 0.33 and 0.16 are the model's own values; the real ones are near
           0.7 and 0.5) and for the README's "level at about 15% motor". Endurance and power are not
           affected: they depend on thrust, not on throttle. F's spread of level throttle is 0.25–0.47.
Harm:      Needs V0 and the throttle-to-speed map, both measurable. A braking propeller at low throttle
           changes glide performance in the model; check what the real controller does at zero throttle.
Evidence:  python3 q08_thrust.py → "50: level at 6.4 m/s: code throttle 0.312 ...; propeller law analytic
           0.714, trimmed with V_PROP=1 0.714", "es: ... 0.156 ... 0.555".
           V_PROP=1: "50cm 2 fails ... | aircraft 0 failure(s) | flight 0 failures".
```

```
Claim:     6 (A4, F9): downwash at the tail is too strong
Verdict:   confirmed with a corrected number. F9 confirmed.
Code:      yes. derivative(): ε = 2·C̄_L/(π·AR). Gradient from that formula with the code's lift slope
           and dihedral: 0.599 (50 cm) and 0.459 (EasyStar) (claim 0.586 and 0.456). Measured static
           margin 0.154 c and 0.112 c (claim 0.157 and 0.114).
Number:    Own lattice at the tail (q09_downwash_vlm.py), mean over the tail span: gradient 0.43 and
           0.35 with a rigid wake along the free stream (A's 0.42 and 0.36 hold), 0.50 and 0.39 with
           the wake in the plane of the tail. The real wake lies between. DATCOM form 0.457 and 0.352
           (formula from memory, unverified). So the gradient is 0.71–0.84 (50 cm) and 0.76–0.85
           (EasyStar) of the code's; A's 0.72 is the lower edge.
           More important: part of that ratio is the wing's lift slope, which the code has 15% high
           (4.36 against 3.81). The proposed change multiplies ε per unit lift, and per unit lift the
           lattice gives 0.80–0.96 of the code's value, not 0.72.
           Own trims (q10_downwash.py): with × 0.72 the neutral glide is 7.37 and 9.79 m/s, the
           restoring incidence −0.17° and +0.39°, static margin 0.224 c and 0.154 c, EasyStar at 10%
           down trim 10.7 m/s: A's numbers hold for A's factor. With × 0.88: 6.56 and 8.88 m/s,
           incidence +0.73° and +0.97°, static margin 0.184 c and 0.130 c, 10% trim 11.7 m/s. With
           × 0.96: 6.13 and 8.40 m/s. The effect is about half of what the claim states.
           F9: 2° of down elevator gives 7.53, 8.46, 9.32, 11.37, 25.80 m/s for tails of 0.0125 to
           0.007 m² at 1.4° of incidence, and 7.53, 7.73, 7.88, 8.09, 8.46 m/s with the incidence
           re-solved (+0.66° at 0.007 m²). F's numbers hold; the "dive" is a trim artefact. The static
           margin does fall, 0.154 → 0.088 c at 0.008 m², which is the real argument for the tail size.
Reality:   Lattice with a flat rigid wake, no roll-up, no body, tail in the wing's plane as coded.
Material:  on its own, no: static margin 0.16–0.22 c against F's p5–p95 of 0.075–0.286 c, and the trim
           speed is re-trimmed with the incidence anyway. It changes the wording of D12 ("8 to 13 m/s"
           becomes 8 to 11–12.5) and, through F9, the stated reason for D3.
Harm:      With × 0.72 and the re-solved incidence, aircraft_test fails one band per airframe (50 cm
           "5 deg rudder: spiral dive airspeed" 11.4 against 12; EasyStar hands-off climb 1.77 against
           2.5). Correcting the downwash without the lift slope fits one of gradient and trim, not both.
Evidence:  python3 q09_downwash_vlm.py → "50cm wake=stream: ... d(eps)/d(alpha): centre 0.446, mean over
           tail span 0.426; eps per CL: ... mean 0.1120 | code: eps per CL 0.1401", "wake=body: ...
           0.504; ... 0.1346", "EasyStar wake=stream ... 0.350", "wake=body ... 0.392".
           python3 q10_downwash.py → "50 downwash x0.72: neutral glide at 1.4 deg incidence 7.37 m/s ...
           incidence restoring 5.91 m/s: -0.17 deg, static margin 0.224 c", "x0.88: ... 6.56 m/s",
           "tail 0.0070 m2: incidence 1.4 deg: ... 2 deg down 25.80 m/s".
```

```
Claim:     7 (B5, A7, A8, F5): power-on flight
Verdict:   confirmed
Code:      yes. Thrust is a force along body x at the centre of gravity, no moment (derivative()).
Number:    Own probe q11_power.py. (a) Wings-level full-throttle climb 2.27 m/s at 5.57 m/s and
           4.58 m/s at 6.99 m/s; spiral root +0.401 per s (doubles in 1.7 s) and +0.756 per s (0.9 s).
           From 1° of bank: 1.30 m/s and 36.6° (50 cm); 0.32 m/s (−0.05 to 0.67) and 53.1° (EasyStar).
           (b) Q/T = 0.003 m: aircraft_test reads 1.069 m/s (50 cm) and 0.477 m/s (EasyStar), both
           bands fail. Rudder for a straight climb: 0.8° at 0.003 m, 1.3° at 0.005, 2.1° at 0.008,
           3.2° at 0.012; "2 to 3°" holds for the upper half of B's range.
           (c) EasyStar thrust line 0.05 / 0.075 / 0.10 m high: hands-off full throttle at 11.9 / 13.0 /
           13.9 m/s against 6.99; elevator for 8.4 m/s +5.0 / +8.0 / +11.0°. All hold.
Reality:   Q/T = C_P·D/(2π·C_T), my own estimate 0.004–0.010 m for 65 mm, and roughly 0.01 m from the
           model's own power and thrust in the climb if the propeller turns at 185 rev/s (assumed);
           B's range holds. The EasyStar's thrust-line height and its built-in thrust angle are not
           known here; a ruler settles it. The owner already lists the missing pitch effect in
           aircraft.h.
Material:  yes. The test band of 2 to 4 m/s holds only at an unstable equilibrium; F's spread from 1° of
           bank is 0.51–1.82 m/s. Touches D10 as a hands-off figure (the wings-level performance figure
           stands), D13 (power changes are the first thing a pilot must learn) and D4 through the
           elevator needed with power.
Harm:      Two parameters (Q/T, thrust-line height), both measurable. aircraft_test's hands-off climb
           check has to become a controlled climb.
Evidence:  python3 q11_power.py → "50: climb 2.27 m/s at 5.57 m/s ...; spiral root +0.401/s (doubles in
           1.7 s); from 1 deg of bank: climb ... 1.30 ... bank at 40 s 36.6", "Q/T = 0.003 m: ... climb
           1.07 m/s, bank -39.1 ... | straight climb needs rudder +0.80 deg", "thrust line 0.050 m: ...
           trims at 11.86 m/s ...; elevator to hold 8.4 m/s: +5.0 deg".
```

```
Claim:     8 (A9): ailerons reverse near the stall
Verdict:   confirmed with a corrected number (the limit is reached, without effect)
Code:      yes. The deflection is added to the panel angle and coefficients() keeps the same lift limit.
Number:    Own probe q12_aileron.py, EasyStar at 7.0 m/s: 6° gives 36% of the linear rolling moment
           (claim 38%), zero at 9.2° (9.3°), reversed from 9.2° to 14.9° (10 to 14°); a 10° step rolls
           to −9.9° after 0.5 s (−10.2°). At 7.5 m/s there is no reversal.
           MAX_AILERON 1.0 against 0.4: 0 failures both, but the output is not identical: the two
           EasyStar rescues differ in the fourth digit (32.123 against 32.124°, 2.470 against 2.469 m).
           So the limit is touched there, with no visible effect; the claim's conclusion stands.
           With the softer stall of claim 2 the reversal is gone (10° gives 67%, 25° gives 54%).
Reality:   A static reversal at 13% lift margin needs the code's stall cliff; holds as an artefact.
           That a down-going flap raises maximum lift is standard, the amount at these Reynolds numbers
           is not confirmable here.
Material:  pilot practice on the EasyStar near the stall (D13). MAX_AILERON = 0.4 in D4 is justified in
           the code by this artefact and is untested either way.
Harm:      None if claim 2 is fixed first; a separate flap-dependent lift limit is then not needed.
Evidence:  python3 q12_aileron.py → "EasyStar at 7.0 m/s ... 6:36% 8:9% 10:-5% 12:-13% 14:-5% ...; zero
           at 9.2; reversed from 9.2 to 14.9", "10 deg aileron step, bank after ... 0.50 s: -9.9".
           V_MAXAIL=1.0 ./v_autopilot_test_gain -v, diff against stock: three lines, all in "rescue".
```

```
Claim:     9 (A6): static thrust assumes a drive better than the project's own range
Verdict:   confirmed (quick check)
Code:      yes. 0.75 N, 100 mm, drive_efficiency 0.48; aircraft_power(config, 1, 0) = 11.10 W including
           1.35 W of avionics, that is 9.75 W for an ideal 4.68 W.
Number:    Own arithmetic: 65 mm and 11.1 W give 0.448 N at 0.30 and 0.613 N at 0.48; 0.75 N through
           65 mm needs 15.0 to 24.0 W. Wings-level climb 2.27 → 1.67, 1.37, 0.99 m/s for 0.61, 0.54,
           0.45 N. All hold. One caution: sizing.py's 0.30–0.45 is battery to thrust power in flight,
           the model's 0.48 is battery to wake. In sizing.py's terms the model has 0.42 in cruise and
           0.32 in the climb, against 0.26–0.39 after sizing.py's own 0.87. The claim stands on the
           static figure, not on that comparison.
Reality:   Design/small-glider.md line 109 states 0.75 N from a 65 mm propeller as a requirement for a
           motor "not chosen". Typical efficiencies of such drives are from memory, unverified.
Material:  yes. 0.98–1.68 m/s against the controller's max_climb of 1.2 and F's p5 of 1.30. Touches D10.
Harm:      none; one bench measurement replaces the number.
Evidence:  python3 q13_static_thrust.py → "disc 65 mm: ideal static power for 0.75 N = 7.20 W; at eta 0.48: 15.01 W, at eta
           0.30: 24.01 W; static thrust from 11.1 W: eta 0.30 -> 0.448 N, 0.48 -> 0.613 N",
           "static thrust 0.45 N: wings-level full-throttle climb 0.99 m/s".
```

```
Claim:     10 (B7): pitch inertia of the 50 cm glider
Verdict:   confirmed with a corrected number (quick check)
Code:      yes. inertia = {0.00038, 0.00031, 0.00067}.
Number:    Short period 26.7 rad/s; 21.8 at 1.5 times and 18.3 at 2.13 times I_yy: holds. Balance shift
           of ±2.8 mm: 6.38 or 5.40 m/s: holds. No verdict of a 50 cm test changes: holds.
           My own rough build-up from the same mass budget gives 3.5 to 5.0·10⁻⁴ (1.1 to 1.6 times),
           lower than B's 4.5 to 6.7·10⁻⁴; both rest on assumed positions, mainly the tail mass.
Reality:   4 g at 0.25 m is 2.5·10⁻⁴ by arithmetic. Positions are assumptions; a swing test settles it.
Material:  no. 18–22 rad/s is at or just below F's p5 of 21.5 rad/s and no decision moves.
Harm:      none.
Evidence:  python3 q14_inertia.py → "Iyy x2.13: V=5.90 short period w=18.3 rad/s z=0.81", "centre of gravity +2.8 mm
           forward: V=6.38". V_IYY=2.13: the only failures are EasyStar bands, because my switch scales
           both airframes.
```

---

## Closing list

**Could not break**
- Claim 2 (stall cliff) and its numbers.
- Claim 3 (fallback needs symmetry). It also survives the corrected wing.
- Claim 5 (thrust law): 0.71 and 0.56 of throttle for level flight.
- Claim 7 (power-on flight), all three parts.
- Claim 9 (static thrust).
- F9 inside claim 6: the tail-size "dive" is a trim artefact.
- A's side of claim 1: roll damping too high by 1.95 and 1.67, dihedral effect nearly right at glide lift, and the 50 cm bank loop fails with the corrected wing.

**Corrected**
- Claim 1, failure count with the corrected wing: 60 → 77 (circulation coupled) or 152 (angle coupled). Linear gain margin 1.73 → 0.85–0.91.
- Claim 1, fallback bank of the EasyStar with the corrected wing: B's 22.1° → 17.4°; 50 cm B's 13.0° → 10.7° (A's 10.8° holds).
- Claim 4, end-of-charge scaling: static thrust × 0.65 → × 0.68–0.80 (central 0.72); zero-thrust speed × 0.81 → × 0.81–0.88 (central 0.84). "2 of 5 flights lost" → lost in the test's scripted 75%-throttle climb, not under the autopilot; under the autopilot one flight of three loses 9.7 m.
- Claim 6, downwash factor: × 0.72 → × 0.80–0.96 per unit lift (0.71–0.85 on the gradient). Neutral glide at the coded incidence 7.37 → about 6.6 m/s (50 cm) and 9.79 → about 8.9 m/s (EasyStar).
- Claim 7b, rudder for a straight climb: "2 to 3°" → 0.8° to 3.2° over Q/T = 0.003 to 0.012 m.
- Claim 8: "identical numbers" with MAX_AILERON 0.4 and 1.0 → identical except the two EasyStar rescues, fourth digit.
- Claim 10, I_yy: 1.5–2.1 times → 1.1–2.1 times.
- Claim 2, small: roll root past the stall +109 → +101 per s (50 cm), +72–77 → +70 (EasyStar); my figure is the peak roll acceleration per roll rate, not an eigenvalue.

**Refuted**
- B3's statement that the dihedral effect shrinks by the same factor as roll damping, and what follows from it: "autopilot_test 0 failures", EasyStar glide spiral neutral (+0.004 per s), fallback bank 13.0° and 22.1°. Lifting line has no rolling moment of a lifting wing in sideslip (−0.122·C_L for the 50 cm wing); with it the bank loop fails even at B's own roll-damping factor (37 failures).
- D's scaling in claim 4 (static thrust alone): the zero-thrust speed does fall with voltage.

**Could not check, and why**
- Every "reality" figure that needs a publication: post-stall lift of plates and foam sections at Reynolds numbers of 30 000 to 150 000, the DATCOM charts, the −0.75/AR + 0.05 form, lithium cell voltages under load, small-drive efficiencies. The network was not tried for these; where I could, I replaced them with a derivation or my own lattice, and say so in each block.
- The lattice is potential flow without a body, at no particular Reynolds number. Wing-body interference and unsteady lift at the loop's 2 Hz (reduced frequency about 0.12) are not in it. I expect both to lower the bank loop's margin further (a high wing adds dihedral effect, unsteady lift adds lag), but I did not measure either.
- D's climb figures "in the autopilot's climb" (1.76 → 1.03 and 3.69 → 2.52 m/s) were not re-measured; only D's test count (1 failure) was.
- The EasyStar's real thrust-line height and thrust angle, the real motor constants and the real asymmetry of a built airframe: none is in the repository.
- Claims 9 and 10 got the quick check the brief allowed.

Files: everything is in `/work/realism-review/V1/`. Start with `/work/realism-review/V1/aircraft_v.c` (variant switches), `/work/realism-review/V1/v1_vlm.py` (lattice and lifting line), `/work/realism-review/V1/q02_bankloop.py` (gain margin) and `/work/realism-review/V1/build.sh`. Test outputs are `ap_*.out`, `ac_*.out`, `fl_*.out` in the same directory; probe outputs are `q*.out` and `v1_vlm_8x4.out`.
