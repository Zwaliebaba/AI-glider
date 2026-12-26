# Verifier 2: world, sensors, actuators, timing (claims 1 to 13)

**Outcome.** None of the thirteen claims fell. Nine survive as stated or with a qualification (1, 2, 4, 6, 8, 9, 10, 12, 13). Four carry a headline number that has to change (3, 5, 7, 11); smaller corrections are in the closing table. The one disagreement between specialists (claim 10: "+60 ms loses 4 of 5" from E against "4 of 15 fail" from D) goes to D: E's count comes from a variable that is not reset between seeds.

**How I checked.** Claims 1, 4, 5, 11 and 12: probes of my own against the unmodified libraries. Claims 2, 3, 6, 7, 8, 9 and 10: my own patched copies of `flight.cpp`, `sensors.cpp` and, for the roll gust, the step function of `aircraft.c`, in `/work/realism-review/V2/src/`. With every hook off these copies reproduce the 745 lines of `autopilot_test -v` and the 41 lines of `flight_test` byte for byte. Claim 13: own derivation plus a rerun of D's probe. I read no specialist's `report.md`. `git -C /work/AI-glider status --porcelain` prints nothing.

**Two facts that touch several claims.**

- In calm air the fallback flights of all seeds are one and the same flight: there are no gusts and no sensor is in the loop. "20 of 20" at 0 m/s is one flight, and the "15 flights" of the fallback table in claim 2 are 11 different flights.
- The test enters the fallback out of a powered climb with the elevator held nose-down. That entry, not the wind, decides part of the outcome in claims 1 and 2.

---

## Claim 1 (C1, F2, D-3): the 1° rudder fallback is proven only in still air

Claim:     1

Verdict:   confirmed. The counts reproduce exactly at 20 and at 60 seeds and survive a change of gust model. Two qualifications on wording, below.

Code:      yes. `simulator/tests/flight_test.cpp` `radio_loss_glides_down_in_a_turn()` builds `Flight flight;` (one default seed) and never calls `set_wind`. `simulator/src/flight.cpp` sets the rudder fallback to 1520 microseconds.

Number:
- C, landed of 20 at 0/1/2/3/4 m/s: 50 cm 20/20/20/17/10, EasyStar 20/17/13/11/9. Mine: identical (own probe, unpatched library, scenario copied from the test). Worst sink 8.9 m/s, top airspeed 17.6 m/s, top bank 70°: identical.
- F, 60 seeds: 100/100/60 % and 100/67/33 %. Mine at 60 seeds: 60/60/36 and 60/40/20 of 60, the same.
- Calm transient of the EasyStar: C 48°, 14.6 m/s, 7.2 m/s of sink. Mine 47.5°, 14.6 m/s, 7.18 m/s.
- Start height, EasyStar, calm: C "from 18 m it hits the ground 9 s later at 6.1 m/s of sink". Mine: from 18 m a crash after 10.9 s at 2.8 m/s of sink and 14.6 m/s of airspeed; from 10 m after 9.4 s at 6.7 m/s; from 25 m a crash; from 40, 60 and 100 m it lands. Same outcome; the sink figure depends on which part of the dive meets the ground.
- Qualification 1: at 0 m/s every seed prints the same line, so the calm result is one flight.
- Qualification 2: from a settled glide before the radio loss (15 s, motor off) the result is 50 cm 20/20/20/17/9 and EasyStar 20/20/20/16/7. The EasyStar's losses at 1 and 2 m/s belong to the climb entry (zoom, stall at 5.3 m/s, dive, then a stall-and-dive cycle of about 6 s between 5.4 and 15.9 m/s that gusts keep alive). The losses of both gliders at 3 and 4 m/s belong to the wind. They are dives out of a speed oscillation, not spirals.
- Attack that failed: with MIL-F-8785C gusts in place of the simulator's (own implementation, see claim 6) the result stays. u, v, w only: 50 cm 20/20/20/14, EasyStar 20/20/15/14. With the roll gust: 50 cm 20/19/18/13, EasyStar 18/11/7/5.

Reality:   no flight data exists for either glider, so the rate itself cannot be confirmed. The mechanism is sound: trim is 1.16 (50 cm) and 1.23 (EasyStar) times the stall speed in F's table, the gust at 4 m/s of wind is 0.8 m/s RMS, the phugoid damping is 0.15 and 0.10, and nothing holds the speed. For the 81 g glider the "crashes" at 4 m/s arrive at 2.1 to 5.7 m/s of sink, the speed of a drop from 0.2 to 1.7 m; whether that is a loss is the question of claim 4. Four of the eleven EasyStar crashes at 4 m/s have less than 2 m/s of sink and break only the airspeed or bank rule.

Material:  yes. The effect is 0 to 50 % of flights lost; F's spread does not remove it. It touches D1 and the "fly only below about 3 m/s" guidance of D12: at 3 m/s the 50 cm glider loses 3 of 20 and the EasyStar 9 of 20 from the climb entry, 4 of 20 from a glide.

Harm:      a test with wind and seeds fails as the software stands (EasyStar 13 of 20 at 2 m/s). It needs a stated pass rate and a fixed entry condition, and the calm case must count as one flight. The pass rate has no meaning until the ground rule of claim 4 is settled.

Evidence:
- `/work/realism-review/V2/c1_fallback 20` gives `50cm W10=4: landed 10/20 crashed 10` and `EasyStar W10=2: landed 13/20 crashed 7` and `EasyStar W10=4: landed 9/20 crashed 11 ... worst crash sink 8.8 m/s ... max airspeed en route 17.6, max bank en route 70`.
- The same with 60 seeds: `50cm W10=4: landed 36/60`, `EasyStar W10=2: landed 40/60`, `EasyStar W10=4: landed 20/60`.
- `/work/realism-review/V2/c1_entry 20 B` gives `entry B EasyStar W10=2: landed 20/20` and `entry B EasyStar W10=4: landed 7/20, crashed 13 (sink>=2: 11, ...)`.
- `/work/realism-review/V2/c1_mil 20` gives `MIL Dryden + roll gust   ES   landed of 20 at W10 = 1/2/3/4 m/s:  18 ... 11 ...  7 ...  5`.

---

## Claim 2 (D-3): fallback and autopilot bank depend on servo centring and trim

Claim:     2

Verdict:   confirmed. The two autopilot numbers reproduce exactly. The fallback table reproduces within 2 flights of 15 in every cell but one, and its low-angle cells are noise from the entry.

Code:      yes. `simulator/src/flight.cpp` `step_servos` is a 40 ms first-order lag and nothing else. `flight/src/control.c` has `ROLL_SUM_LIMIT = 0.3f`, and the surface command is `rudder_per_roll` (0.25) or `aileron_per_rate` (0.30) times the sum.

Number:    own derivation of the integrator's worth: 0.3 × 0.25 × 25° = 1.9° of rudder (50 cm), 0.3 × 0.30 × 25° = 2.3° of aileron (EasyStar). Same as D.

Autopilot with a fixed offset at the surface, flights of 15 that miss a band (own patched probe):

| Offset | D | Mine |
|---|---|---|
| Rudder +3°, 50 cm | 10 | 10, all on "level: bank right" |
| Rudder +2°, 50 cm | not given | 0 |
| Rudder −3°, 50 cm | not given | 15 |
| Aileron +2°, EasyStar | 12 | 12 |
| Aileron +1°, EasyStar | not given | 0 |

Fallback, landed of 15, 50 cm / EasyStar:

| Real surface angle | D | Mine, entry as in the test | Mine, from a settled glide |
|---|---|---|---|
| Rudder 0° | 13 / 5 | 13 / 1 | 12 / 11 |
| Rudder 0.5° | 11 / 9 | 12 / 9 | 12 / 10 |
| Rudder 1.0° | 13 / 13 | 13 / 13 | 11 / 13 |
| Rudder 1.5° | 15 / 8 | 15 / 10 | 11 / 13 |
| Rudder 2.0° | 14 / 9 | 14 / 9 | 14 / 9 |
| Rudder 2.5° | 12 / 0 | 12 / 1 | 15 / 1 |
| Rudder 3.0° | 1 / 0 | 1 / 0 | 9 / 1 |
| Elevator 1° nose-up | 10 / 3 | 10 / 3 | 8 / 9 |
| Elevator 2° nose-up | 1 / 0 | 1 / 0 | 7 / 5 |

- The one cell that differs (EasyStar at 0°: 5 against 1) is the calm flight. D changes the fallback pulse, which acts only after the radio loss; I add a fixed offset at the surface, which is also there in the climb. The single calm flight lands with one and crashes with the other.
- What is robust: the EasyStar fails from 2.5° of real rudder up, from either entry; 2° of nose-up elevator halves the landing rate or worse; an autopilot offset beyond the integrator's worth leaves a steady bank error.
- What is not robust: the up-and-down EasyStar numbers between 0° and 2° (5, 9, 13, 8, 9), the 50 cm cliff at 3° (1 of 15 from the climb, 9 of 15 from a glide) and the EasyStar at 1° of elevator (3 against 9).
- The sign matters: −3° of rudder fails 15 of 15 where +3° fails 10.
- Aileron +3° on the EasyStar loses all 15 flights before the autopilot is engaged, in the test pilot's rudder-only climb. That is a property of the test scenario and should not be quoted as an autopilot result.

Reality:   1° on a rudder of about 20 mm chord is 0.35 mm at the trailing edge (own derivation). "Centring within 0.5 to 1°, play 0.5 to 2°" is from memory, unverified; I cannot confirm it here. The pilot's transmitter trim does not reach the fallback pulse or the autopilot's outputs, so the mechanical centring carries the whole margin.

Material:  yes. F's "smallest rudder angle that ends in a spiral dive" spans 3 to 6° (50 cm) and 3 to 8° (EasyStar); a centring error of 1.5 to 2° on top of the commanded 1° reaches the lower end. The two uncertainties are of the same size and add. Touches D1, D4, D6.

Harm:      an offset in the simulator must be a constant per flight with both signs tested, not noise. With offsets in the test, `holds` fails by design from 3° (50 cm) and 2° (EasyStar); that is a finding about the controller, not a defect of the test.

Evidence:
- `/work/realism-review/V2/c2_autopilot` gives `rudder off by +3 deg  50cm: flights failing 10/15, checks failing  10, lost 0` and `aileron off by +2 deg  ES  : flights failing 12/15`.
- `/work/realism-review/V2/c2_fallback 5 A` gives `rudder really at 2.5 deg (seen 2.50): 12 ( 2) |  1 ( 2)`; with `5 B` it gives `rudder really at 0.0 deg (seen -0.00): 12 ( 3) | 11 ( 4)`.

---

## Claim 3 (C3): the air never rises

Claim:     3

Verdict:   confirmed with a corrected number.

Code:      yes. `simulator/src/flight.cpp` `step_wind()` kicks the vertical gust with 0.08 × the mean wind, zero mean, nothing in calm; `wind()` adds only the profile. `flight/src/control.c` steers height with the throttle only.

Number:
- Throttle reaches zero at 0.8 to 0.85 m/s of rising air on both gliders. Same as C.
- (a) C: "8 / 46 / 85 m (50 cm) and 16 / 54 / 93 m (EasyStar) within 60 s". Mine, uniform lift from the moment the autopilot takes over: after 60 s 7.1 / 37.4 / 68.6 m and 13.1 / 43.5 / 74.1 m; after 75 s 8.4 / 46.5 / 85.4 m and 15.5 / 53.5 / 91.8 m. C's figures are the values after 75 s (15 s of settling plus 60 s of watching). The 60 s values are 17 to 20 % lower. The steady climb is the lift minus about 0.9 m/s.
- (b) C: 2 of 3 flights of the 50 cm glider still airborne after 600 s. Mine: 2 of 5 (seeds 2 and 3 of seeds 1 to 5, which agrees with C if C flew seeds 1 to 3), 1.27 and 1.30 km downwind; EasyStar 0 of 5. With a core of 1.0 m/s: 0 of 5. With a radius of 25 m: 0 of 5. With a core of 2.0 m/s: 2 of 5. The flyaway needs a core of at least 1.5 m/s and a radius of at least 40 m at circle height.

Reality:   partly confirmed by a calculation of my own, with formulas from memory, unverified. Convective scaling (vertical gust about 1.34 w* (z/zi)^(1/3), w* about 1.8 m/s for 200 W/m² and a 1000 m layer) gives 0.3 m/s at 2 m, 0.75 m/s at 30 m and 1.1 m/s at 100 m, so C's "0.3 to 0.7 m/s" is, if anything, low. For thermals, Allen's model as I remember it gives about 1.1 m/s and a 32 m radius at 30 m of height, so a 1.5 m/s core of 40 m radius at 30 m is the strong end of a good day. That models fly away in thermals is established free-flight practice.

Material:  (a) touches D6 and D10, but only in sustained lift above 0.85 m/s; a straight pass through a 40 m thermal lasts about 12 s. It is a ceiling question, not a stability question. (b) touches D2: a flyaway after radio loss is a different class of outcome and worth a what-if scenario.

Harm:      convective gusts in the default weather would break the height band of `holds` unless the band scales with them. A thermal has three free parameters that cannot be identified without flight data, so it belongs in a named scenario with stated parameters. A test "lands within N seconds after radio loss" would be decided by the seed.

Evidence:
- `/work/realism-review/V2/c3_lift` gives `50cm updraught 1.5 m/s: above target after 15/30/60/75 s:   10.5   19.5   37.4   46.5 m; climb 30-75 s 0.60 m/s; mean throttle 0.000`.
- `/work/realism-review/V2/c3_thermal 1.5 40` gives `50cm thermal core 1.5 m/s radius 40 m: still airborne after 600 s 2/5`; `c3_thermal 1.0 40` gives `50cm thermal core 1.0 m/s radius 40 m: still airborne after 600 s 0/5`.

---

## Claim 4 (C4): "landed" accepts a wing-tip strike

Claim:     4

Verdict:   confirmed.

Code:      yes. `simulator/src/flight.cpp` `check_ground()`, lines 177 to 180: `s.velocity.z < 2.0 && airspeed() < 10 && |bank| < 35 && pitch > -25`, the same constants for both airframes, airspeed and not ground speed.

Number:    own probe, unpatched library.
- A tip is the first point to touch above 19.1° of bank (50 cm; C 18.7°) and above 9.4 to 9.8° depending on pitch (EasyStar; C 9.3°).
- EasyStar in the autopilot's radio-loss circle: "landed" 20 of 20 at 0, 2 and 4 m/s; a tip first in 60 of 60; bank median 19.2 / 19.1 / 19.4°; ground speed median 8.6 / 8.1 / 8.5 m/s, largest 12.4 m/s. By "no tip first and ground speed below 10 m/s": 0 of 20 at each wind. All as C says.
- Added: the 50 cm glider lands at 18.0 to 18.3° of bank in calm air, about 1° below its tip threshold, so its "no tip strike" is marginal; at 4 m/s a tip is first in 5 of 20.
- Added: the EasyStar's 1° rudder fallback also lands at 15.9° of bank, above its 9.4°, so the same holds for D1.

Reality:   geometry and arithmetic hold. The EasyStar arrives with 27 J of kinetic energy, the 50 cm glider with 1.7 J; one rule for both has no physical basis. Whether a tip strike at 8.5 m/s damages a foam glider cannot be derived here: "landed softly" is the wrong label, and "crashed" is not proven either.

Material:  yes. The classification flips from 20 of 20 to 0 of 20; no parameter spread moves 19° of bank below 9.4°. Touches D2, D8, D13 and, through the fallback landing, D1.

Harm:      a stricter binary rule turns every circle landing of the EasyStar into a crash and changes the verdict of existing tests. A three-way outcome (clean, rough, crash) avoids hiding that behind a pass. Ground speed in place of airspeed makes upwind and downwind landings differ, which the tests must then fix.

Evidence:  `/work/realism-review/V2/c4_tip` gives `ES   pitch +0 deg: a tip is the first point to touch above 9.4 deg of bank` and `ES   W10=4: 'landed' 20/20, tip first 20/20, landed by 'no tip first and ground speed < 10' 0/20 | bank median 19.4 (16.5..21.4), ground speed median 8.5 (5.7..12.4)`.

---

## Claim 5 (C5): wind always from the north hides an estimator failure

Claim:     5

Verdict:   confirmed with a corrected number.

Code:      yes. `simulator/src/flight.cpp` `wind()` has a fixed direction and the throw a fixed heading; `simulator/src/sensors.cpp` clamps the tube at zero in a tailwind; `flight/src/estimator.c` marks the tube failed for good after `FAILED_AFTER_MS = 2000` of rejected readings.

Number:
- Thrown downwind, tube written off within 3 s. C: 1 of 20 at 3 m/s, 1 to 2 of 20 at 4 m/s, 14 of 20 at 6 m/s. Mine (own probe, unpatched library, `set_wind(-W)`), 100 seeds: 3 % at 3 m/s, 33 to 34 % at 4 m/s, 53 to 55 % at 5 m/s, 68 % at 6 m/s.
- C's own probe rerun with 100 seeds at 4 m/s: 19 of 100 (50 cm) and 22 of 100 (EasyStar). Its first 20 seeds give 1 and 2. **"1 to 2 of 20 at 4 m/s" is a lucky draw; the rate is 20 to 35 %.** The figures at 3 and 6 m/s stand.
- Carried tail to wind for 5 s, turned, thrown into the wind. C: 2 of 20 at 4 m/s; 10 and 13 of 20 at 6 m/s. Mine, 40 seeds, throw 0, 1 or 3 s after the turn: 1 to 3 of 40 at 4 m/s; 20 to 27 of 40 at 6 m/s. Holds.
- After the loss, 50 cm at 4 m/s. C: up to 10.7 m/s while believing 8.5 m/s, 18 to 22 m below target. Mine, three such flights: 11.8 to 12.4 m/s true (1.84 to 1.94 of cruise), 12.6 to 22.1 m below target, throttle saturated in two, status READY and the autopilot in control throughout. The EasyStar holds height but flies 14.2 to 14.5 m/s at 4 m/s of wind and 17.5 to 18.7 m/s at 6 m/s.
- My rate and C's rate at 4 m/s differ (34 against 20 %). The probes turn the wind in different ways and wait differently before the throw; I did not resolve it further.

Reality:   the mechanism is arithmetic on the code and holds. Throwing downwind is a pilot error; carrying the glider tail to wind and then turning to throw is ordinary handling, so the second scenario is the relevant one, at 3 to 8 % for 4 m/s and over half at 6 m/s. A real two-way sensor reads slightly negative in a tailwind where the simulator reads zero; the estimator treats both alike.

Material:  yes, and independent of the airframe parameters. Touches D5, D9, D6 and D13.

Harm:      wind direction and launch heading become two more test dimensions, so each test must fix them. With the direction at its present value the output must stay byte-identical. The remedy belongs in the estimator (no permanent failure before the throw), not in the simulator.

Evidence:
- `/work/realism-review/V2/c5_tailwind D 5 0.5 100` gives `50cm W10=4: ... within 3 s of the throw 34/100` and `ES   W10=4: ... 33/100`.
- `/work/realism-review/C/tailwind 180 4 100` (rerun of C's probe, output kept in `/work/realism-review/V2/c5_C_rerun_4_100.csv`): tube failed in 19 of 100 and 22 of 100.
- `/work/realism-review/V2/c5_after 4` (carried tail to wind, turned, thrown) gives `50cm W10=4 seed 2: tube written off; ... fastest true airspeed 11.8 m/s (1.84 of cruise) while believing 6.9; lowest height -22.1 m against target; mean throttle 1.00; ... status 0`.

---

## Claim 6 (C6, C7): the gust model

Claim:     6

Verdict:   confirmed in all three parts, with one limit on "passes under the MIL model".

Code:      yes. `simulator/src/flight.cpp` `step_wind()`: `fade = kStep / 2.0`, kicks of 0.20, 0.20 and 0.08 × the mean wind, one vector for the whole aircraft.

Number:
- (a) Constants, own derivation from the formulas in the JSBSim file C saved (lines 287 to 290 of `/work/realism-review/C/sources/jsbsim/FGWinds.cpp`): wind at 20 ft is 0.915 of W10 on the simulator's profile, so the vertical intensity is 0.0915 × W10; horizontal 0.180 / 0.173 / 0.157 / 0.141 × W10 at 2 / 10 / 30 / 60 m; lengths 23.1 / 67.4 / 152 / 220 m and 3 / 10 / 30 / 60 m. All as claimed.
- (a) Measured with my own implementation of that model, 50 cm, 30 m, W10 = 4 m/s, 20 seeds, simulator against MIL: speed scatter 0.52 against 0.34 m/s, lowest speed 0.79 against 0.90 of cruise, estimator speed error 1.39 against 0.50 m/s. Identical to C.
- (a) The repository's `autopilot_test`, unchanged, linked against my copy: 0 failures under MIL u, v, w. With the roll gust added: 2 failures (EasyStar, 4 m/s, seed 5, bank −14.6° against a band of −13°). Cause: after the test pilot's rudder-only climb the EasyStar was banked 11.4° at hand-over, beyond the 10° below which the autopilot levels the wings (`2 * LEVEL_WITHIN` in `flight/src/autopilot.c`), so it kept that bank as its target, as designed. It is not a control failure, but "passes under MIL" holds only without the roll gust.
- (b) Bank scatter at 4 m/s, simulator against MIL with roll gust: EasyStar 0.68° against 1.39° (C 0.68 / 1.40); 50 cm 2.04° against 1.98° (C 2.04 / 2.13). MIL u, v, w without the roll gust gives 0.25° (EasyStar) and 0.58° (50 cm). In the simulator the bank disturbance comes from the 2 s side gust through the dihedral; in the MIL model nearly all of it comes from the roll gust. "Match by accident" is right.
- (c) 0.85 − 0.06 × 4 = 0.61. Stall over cruise is 5.10 / 6.4 = 0.80 (50 cm) and 6.61 / 8.4 = 0.79 (EasyStar) in F's table. At 2 m/s the band is 0.73, also below the stall. The present test already reaches 0.79 of cruise at 4 m/s.

Reality:   the u, v, w constants are confirmed from an openable source, as far as the saved file can be trusted; I could not compare it against upstream. The roll gust spectrum (C's and mine) is from memory, unverified against the standard; the alternative form in the same JSBSim file gives 6.2°/s (EasyStar) and 10.3°/s (50 cm) against 5.2 and 10.2°/s, the same size. Limit: MIL-F-8785C describes open terrain and full-size aircraft. "Not weaker than the standard" is shown; "not weaker than a small field with trees" is not.

Material:  (a) is the opposite of a deficiency for D6: the speed test is harder than the standard at height. (b) touches D6 and D4 for the EasyStar: twice the bank scatter, still far inside the 13° band. (c) touches D11 and D6: the band does not guard the stall.

Harm:
- A roll gust makes `holds` fail for a scenario reason: at 4 m/s 2 of 20 EasyStar hand-overs are banked beyond 10°, and 1 of the 15 flights of `holds` then misses its bank band. The hand-over has to level the glider first, or the test fails for the wrong reason.
- Replacing the gusts by MIL u, v, w makes the speed test easier (0.34 against 0.52 m/s), which is a weaker test.
- Raising the lowest-speed band to the stall would fail today's test under today's gusts (lowest 0.79), so the band cannot simply be raised.

Evidence:
- `/work/realism-review/V2/c6_gust 20 4 holds` gives `50cm W10=4 MIL Dryden : ... airspeed sd 0.34 m/s, lowest speed 0.90 of cruise ..., estimator speed error worst 0.50` and `ES   W10=4 MIL Dryden + roll gust : ... bank sd 1.39 deg`.
- `/work/realism-review/V2/c6_aptest 1 0` ends with `0 failures`; with `1 1` it prints `FAIL level: bank to the left, deg  -14.566  [-13, 5]` and `2 failures`.
- `/work/realism-review/V2/c6_engage` gives `ES   MIL Dryden + roll gust : estimated bank at hand-over: sd 5.0 deg, largest 11.4 deg, at or beyond 10 deg ... in 2 of 20`.

---

## Claim 7 (D-1): a failed sensor is only ever silent or zero

Claim:     7

Verdict:   confirmed with a corrected number (the barometer excursion).

Code:      yes. `simulator/src/sensors.h` has `enum class Fault { None, Gnss, Airspeed, Barometer, Compass, Inertial }`; `Sensors::step` makes the airspeed read zero and the others fall silent.

Number:    own patched probe, the `broken_sensor` scenario, 2 m/s of wind, seeds 1 to 20, 120 s after the fault; 50 cm / EasyStar.

| Fault | Noticed by the estimator | D | Mine |
|---|---|---|---|
| Airspeed stuck | 0 of 20 | below 0.8 of cruise 13 / 12; bank beyond 45° 6 / 7; on the ground 3 / 6 | 12 to 13 / 10 to 12; 4 to 5 / 4; 5 / 6 to 7 |
| Airspeed pressure × 1.5 | 0 of 20 at 2 m/s | below 0.8 of cruise 15 / 15 | 20 / 19 of 20 |
| Barometer stuck | 0 of 20 | height wanders up to 112 m / 34 m | up to 59 m / 61 m; 72 m (EasyStar) at 4 m/s; 23 m / 34 m in calm |
| Roll gyro +2°/s | 0 of 20 | attitude error up to 12.6° / 10.7° | 12.4° / 10.7° |

- **The barometer figure is not a property of the airframes.** With the barometer stuck the height loop is open and the error is a drift that grows with time; "112 m against 34 m" is the largest value of D's sample. In mine both gliders drift by 50 to 70 m, and 4 to 6 of 20 (50 cm) and 2 to 3 of 20 (EasyStar) reach the ground.
- My "below 0.8 of cruise" counts include the flights that ended on the ground, where the airspeed reads zero.
- Pressure × 1.5 needs wind to go below 0.8 of cruise: in calm air the lowest is 0.81. That is still at the stall (0.79 to 0.80).
- Roll gyro +0.5°/s: 2.8° / 2.4°.
- In every injected case the autopilot status stays READY and the supervisor never falls back. The simulator's own two faults are flagged in 20 of 20.

Reality:   trapped pressure, a partly blocked tube and a sensor that repeats its last value are ordinary failure modes (from memory, unverified, uncontroversial). A 2°/s step of the gyro offset is a high-side what-if; a turn-on offset near 0.5°/s is typical (from memory), and that case costs under 3°.

Material:  yes: stall and ground contact, beyond any parameter spread. Touches D9 and D5.

Harm:      none for adding fault kinds. A test that demands "noticed" fails today; that is a finding about the estimator. A stuck-value detector tuned on the simulator's assumed noise level would be tuned to an assumption.

Evidence:  `/work/realism-review/V2/c7_faults` gives `50cm airspeed: last reading repeated exactly : estimator flags a sensor  0/20, autopilot status not READY  0, fallback  0 | below 0.8 cruise 13, bank > 45 deg  4, on the ground  5` and `50cm barometer: trapped pressure, noise goes on : estimator flags a sensor  0/20 ... height off by up to  59.3 m` and `50cm roll gyro offset +2 deg/s : ... attitude error up to 12.4 deg`.

---

## Claim 8 (D-2): the airspeed scale error is modelled at 1.5 % of speed

Claim:     8

Verdict:   confirmed. The 15.6 % follows from the PX4 code and applies to the chosen sensor. The claim joins two different stories, and that must be kept apart in the report.

Code:      yes. `simulator/src/sensors.cpp`: pressure × (1 + N(0, 0.03)) and a 0.3 Pa offset, so 1.5 % in speed; `flight/src/estimator.c` uses the plain square root.

Number:
- Own evaluation of `calc_IAS_corrected` written from the C++ text in `/work/realism-review/D/sources/px4_airspeed.cpp`: at a true 6.4 m/s the chip reads 17.9 Pa, the plain formula says 5.41 m/s, PX4 says 6.41 m/s: 15.6 % low. Same as D. Between 15 and 45 Pa at the chip it is 15.6 to 16.5 %.
- In that PX4 model the tube length does not matter (its term is 0.003 Pa); the error comes from the probe terms. The second model in the same file (Sensirion's hose formula) gives 13 % low for 20 cm of 1.5 mm tube, 3 % for 5 cm and 1.6 % for 20 cm of 2.5 mm tube. The error is a property of the installation, between about 2 and 16 %.
- Reading too high, flights of 15 that miss a band: +10 % EasyStar 2; +15 % EasyStar 9 and 50 cm 2; +20 % 15 and 8. Identical to D.
- Reading 15.6 % low: true speed 1.22 of cruise (D 1.18; the false wind estimate adds speed through the 0.15 × wind term), level power +21 % (50 cm; D +18) and +35 % (EasyStar; D +31).

Reality:   `Design/glider-design.md` line 48 names the Sensirion SDP31, so the correction applies in kind. PX4's constants are fitted to its own reference probe; for a home-made tube the size is unknown. **The mechanism makes the sensor read low**, so the glider flies fast: safe for the stall, costly in power. The band failures in the claim are for reading too high, which this mechanism does not produce. An over-reading needs another cause (a static port in suction, a probe in accelerated flow) and none is substantiated.

Material:  yes against the modelled 1.5 %. +21 to +35 % of power is as large as F's whole spread of level power (2.68 to 4.24 W around 3.14 W). Touches D10 and D5; D11 only if an over-reading is shown to be possible.

Harm:      a ±15 % scale error in every flight fails all 15 flights of `holds`, because the bands are on true speed; the bands would have to be on indicated speed. The estimator books a scale error as wind. If the software gets the PX4 correction, the residual error matters, not the 15 %.

Evidence:
- `python3 /work/realism-review/V2/c8_px4.py` gives `chip reads  17.9 Pa: plain formula  5.41 m/s, PX4  6.41 m/s -> plain reads -15.6 %`.
- `/work/realism-review/V2/c8_airspeed` gives `airspeed reads +15.0 % of speed  ES  : flights failing  9/15`; `c8_airspeed power` gives `50cm reading -15.6 % of speed: true speed 1.225 of cruise, electrical power level 3.83 W (+21 %)`.

---

## Claim 9 (D-4): the compass is modelled as calibrated

Claim:     9

Verdict:   confirmed, with one change of wording.

Code:      yes. `simulator/src/sensors.cpp` gives the compass an offset of 0.02 of the field per axis.

Number:    own patched probe, 50 cm / EasyStar.
- Offset 0.1 on x and y: heading error up to 22° / 25° (D 24°), wind estimate off by up to 3.3 / 5.1 m/s (D 3.4 to 4.6), 0 of 15 miss a band.
- Offset 0.3: 10 / 10 of 15 fail (D 11 / 10), heading error up to 124° / 180° (D 140 to 180°), wind estimate off by up to 14.8 / 21.7 m/s (D 21 to 23).
- Offset 0.2: 3 / 5 of 15 fail.
- Own derivation: the horizontal field is cos 67° = 0.39 of the total; 0.141 across gives 20°; 0.42 exceeds 0.39, so any heading error is possible.
- **"Nothing is reported by the estimator" is true only at the status level.** The autopilot status stays READY in every flight. Inside the estimator the compass is marked "not ok" at some time in 5 of 5 flights at 0.3 (GNSS too) and in 2 to 4 of 5 at 0.2; nothing is marked failed for good and nothing reaches the status.

Reality:   an uncalibrated offset of 0.1 to 0.3 of the field beside a motor and battery leads is plausible (from memory, unverified). 0.02 after calibration is plausible.

Material:  0.1 misses no band, so it is not material to D6. 0.3 is. Touches D5 and D9.

Harm:      none for an offset parameter. An offset that follows the motor current would be a parameter without data.

Evidence:  `/work/realism-review/V2/c9_compass` gives `compass offset 0.30 on x and y  50cm: flights failing 10/15` and `wind 2 m/s, 5 seeds: heading error up to 124 deg, wind estimate off by up to 14.8 m/s, estimator flags a sensor in 5/5, status not READY in 0/5`.

---

## Claim 10 (D-6, E2): the loop has none of the real boards' delays

Claim:     10

Verdict:   confirmed. D and E disagree on one count; D is right.

Code:      yes.
- Simulator: I injected a gyro step and found the first changed rudder command 5 or 10 ms after the sample that carries it, then the 40 ms lag. No pulse period.
- Boards: `supervisor/target/main.c` `UPDATE_MS = 5`; `supervisor/target/hardware.c` `SERVO_PERIOD_US = 20000` with the compare value changed only between pulses; `supervisor/include/supervisor/crsf.h` 420000 baud and a 26-byte frame.

Number:
- Budget, own derivation: wire 26 × 10 / 420000 = 0.62 ms; loop 0 to 5 ms; latch 0 to 20 ms; pulse 1 to 2 ms. Mean 14.6 ms, largest 27.6 ms. Claim: 13 to 15 ms, up to 28 to 29 ms.
- 50 cm, pure delay (own patched probe): up to +40 ms 0 of 15 flights miss a band; +50 ms 3 of 15, all at 4 m/s; +60 ms 4 of 15 (9 checks), none lost; +80 ms 9 of 15.
- **E's "+60 ms loses 4 of 5" does not reproduce.** At +60 ms and 4 m/s the largest bank per seed is 11, 54, 13, 51 and 18°; no flight passes 60°, leaves the autopilot or reaches the ground. In `/work/realism-review/E/delay.cpp` the variable `worst` is declared outside the seed loop and never reset, so once one seed passes 60° every later seed counts as lost. E's line "bank_max 78.3 ... 4 of 5" is seed 2 and the three after it. In my probe one seed passes 60° at +65 ms and two at +70 ms, and they recover.
- Board timing alone: bank scatter +12 to +17 % depending on the phase between frames and pulses (claim 17 to 19 %), `holds` passes. Plus 20 ms: passes. Plus 30 ms: one check fails. Plus 40 ms: nine checks fail. Identical to the claim.
- EasyStar: no band missed up to +240 ms. A lag of 80 or 150 ms in place of 40: no band missed.
- Frequency: the nominal loop has its bank energy at 2.1 to 2.3 Hz; at +60 ms the oscillation is at 1.7 to 1.9 Hz.

Reality:   the budget rests on the repository's own constants and holds. The three unknowns stay unknown: servo dead time, the inertial chip's filter and the flight computer's step. The known timing uses about 15 of the roughly 45 ms the 50 cm loop tolerates before its first band fails.

Material:  only for the 50 cm stand-in, whose roll time constant is 0.021 s in F's table. Touches D4 and D14: the Ranger has ailerons and other roll dynamics, so the margin does not transfer. No effect on the EasyStar.

Harm:      with a 20 ms latch the result depends on the phase between the 10 ms frames and the 20 ms pulses (2.30° against 2.42° in my runs), so the phase should be drawn per flight. Every baseline output changes once a delay is the default.

Evidence:
- `/work/realism-review/V2/c10_delay delay 50` gives `pure delay +60 ms  50cm: flights failing  4/15, checks failing   9, lost 0`.
- `/work/realism-review/V2/c10_lost` gives `+60 ms, wind 4: seed 1 max bank 11 seed 2 max bank 54 seed 3 max bank 13 seed 4 max bank 51 seed 5 max bank 18 | beyond 60 deg 0/5, ... no longer flying on the autopilot 0/5`.
- `/work/realism-review/V2/c10_latency` gives `gyro reading changes from ms  5 ...: commanded rudder first differs at ms 10` and `... from ms 10 ...: ... at ms 20`.
- `/work/realism-review/V2/c10_delay board 50` gives `board timing + 40 ms dead time  50cm: flights failing  5/15, checks failing   9, lost 0`.

---

## Claim 11 (D-10): at touchdown the estimator does not feel the stop

Claim:     11

Verdict:   confirmed with a corrected number.

Code:      yes. `check_ground()` sets velocity and rates to zero in one 1 ms step; `simulator/src/sensors.cpp` takes acceleration from velocity differences and clips at 16 g, which is 0.157 m/s per axis.

Number:    own probe, unpatched library, 0 and 2 m/s of wind, 5 seeds.
- Change of the estimator's velocity over the stop: 0.00 to 0.15 m/s (D 0.16).
- One second later it believes 4.7 to 6.3 m/s (50 cm; D 5.3 to 6.4) and 7.0 to 8.4 m/s (EasyStar; D 7.5 to 10.2).
- Tube failed for good after 2.0 s.
- **"Sensor fault" is reported after 2.0 to 2.1 s, not at 5 s.** D's figure is the next mark of a probe that samples at 2 s and 5 s.
- "Landed" after 6.3 to 9.1 s (50 cm) and 7.7 to 12.0 s (EasyStar) (D 6.5 to 13.8). The supervisor is in fallback at 30 s.

Reality:   a real landing stops over 0.1 to 1 s, at most a few g, inside the accelerometer's range. This is an artefact of the instant stop.

Material:  it decides whether anything after touchdown can be tested (landing detection, disarming). No decision in the air rests on it. Touches D2 and D13.

Harm:      a slide with constant deceleration is enough and adds one parameter. Contact springs would add stiffness. Tests that depend on the landing detection time change.

Evidence:  `/work/realism-review/V2/c11_touch` gives `50cm W0 seed 1: landed, true ground speed at touch 6.2 m/s; estimator ground speed just before 6.2, change over the stop 0.14, 1 s later 5.9 m/s; tube failed for good after 2.0 s; ... 'sensor fault' after 2.0 s; 'landed' after 8.1 s; mode at 30 s 3`.

---

## Claim 12, quick check (D-8, A10): a stopped propeller has no drag

Claim:     12

Verdict:   confirmed. The arithmetic holds; the upper end of D's range does not fit a stopped propeller.

Code:      yes. `sim/src/aircraft.c` `thrust()` returns `static_thrust * throttle * fade`, which is zero at zero throttle; there is no drag term.

Number:    own probe against the library: 0.1 of the 100 mm disc (7.9 cm²) raises the sink from 0.855 to 0.975 m/s, +14.0 %, glide ratio 6.83 to 5.96. The 65 mm propeller: +6.0 %. A's +8 cm²: +14.3 %. Own cross-check: the glider's whole drag area at trim is 54 cm², and 7.9 / 54 is 14.5 %.

Reality:   from memory, unverified. The blades of a two-blade propeller cover roughly 8 to 12 % of the disc, with a drag coefficient of 0.6 to 1.0 on blade area, which is 0.05 to 0.12 of the disc. D's 0.1 is plausible; 0.2 to 0.3 of the disc is a windmilling propeller, not a stopped one. A's blade-area basis is the sounder one. A folding propeller is near zero.

Material:  +14 % of sink is inside F's spread of the sink (0.781 to 0.993 m/s, −9 to +16 %). It is one more term of the size of the uncertainty. Touches D10 and D14.

Harm:      one more parameter that cannot be identified without a glide test.

Evidence:  `/work/realism-review/V2/c12_prop` gives `0.1 of the disc, 100 mm propeller  drag area +0.00079 m2: speed 5.90 m/s, sink 0.975 m/s (+14.0 %), glide ratio 5.96`.

---

## Claim 13, quick check (D-9): the hand that holds the glider does not move

Claim:     13

Verdict:   confirmed for the offset by own derivation; the attitude figure only by rerunning D's probe. Not material.

Code:      yes. The simulator holds the glider still before the throw; `flight/src/estimator.c` `align()` averages 400 samples, 2 s.

Number:    own derivation: a 2°/s sine of 4 s period averaged over the 2 s window around its peak leaves 2 × 2/π = 1.27°/s; with D's axis weights (0.5, 1, −0.5) that is 1.56°/s. D: 1.55°/s. This is the worst phase; over a random phase the RMS is about 1.1°/s. Attitude error up to 5.0° (50 cm) and 5.6° (EasyStar): rerun of D's probe, same output, not measured independently.

Reality:   a sway of 2°/s in a hand is plausible (from memory, unverified).

Material:  no. D's own output shows 0 of 15 flights of `holds` failing with the sway, and the error falls to 2 to 3° within 20 s.

Harm:      none.

Evidence:  `/work/realism-review/D/probe_hand 1` (rerun, output kept in `/work/realism-review/V2/c13_D_rerun.txt`) gives `sway 2 deg/s  50cm  held  3.0 s | ... gyro offset error  1.55 deg/s |  2 s:  3.06 deg ... |  5 s:  4.99 deg ... | 20 s:  2.96 deg`.

---

## Closing list

**Could not break:** 1, 2, 4, 6, 8, 9, 10, 12, 13.

**Corrected (old to new):**

| Claim | Old | New |
|---|---|---|
| 3 | Climbs 8 / 46 / 85 m and 16 / 54 / 93 m "within 60 s" | Those are the values after 75 s; after 60 s it is 7 / 37 / 69 m and 13 / 44 / 74 m |
| 3 | 2 of 3 flights still airborne | 2 of 5 over five seeds; none with a 1.0 m/s core or a 25 m radius |
| 5 | Thrown downwind at 4 m/s: 1 to 2 of 20 | 19 to 34 of 100 (C's own probe: 19 and 22 of 100) |
| 7 | Barometer stuck: height wanders up to 112 m / 34 m | 50 to 70 m for both gliders in my sample; an open-loop drift without a bound |
| 11 | "Sensor fault" at 5 s | After 2.0 to 2.1 s |
| 10 | +60 ms loses 4 of 5 flights (E) | None lost; 4 of 15 miss a band (D). E's counter is not reset between seeds |
| 10 | Bank RMS +17 to 19 % with board timing | +12 to +17 %, depending on the phase |
| 8 | True speed 1.18 of cruise, power +18 % / +31 % | 1.22 of cruise, +21 % / +35 % |
| 2 | EasyStar fallback at 0° of rudder: 5 of 15 | 1 of 15 with the offset present in the climb, 11 of 15 from a settled glide: the cell is decided by the entry |
| 1 | From 18 m, ground at 6.1 m/s of sink | 2.8 m/s of sink at 14.6 m/s airspeed; a crash either way |

**Refuted:** no claim as a whole. Four statements inside claims do not hold as worded:
- Claim 10: "+60 ms loses 4 of 5 flights".
- Claim 9: "nothing is reported by the estimator". The estimator marks the compass "not ok" in every flight at 0.3; only the status stays READY.
- Claim 8: the band failures need a sensor that reads too high, and the documented mechanism makes it read low.
- Claim 6, in part: `autopilot_test` passes under the MIL model only without the roll gust.

**Wording the final report should change:**
- Claim 1: the calm result is one flight, and the EasyStar's losses at 1 to 2 m/s need the climb entry: from a settled glide none is lost up to 2 m/s.
- Claim 2: quote the cliffs (EasyStar from 2.5° of rudder, the autopilot from 3° of rudder or 2° of aileron), not the low-angle counts.

**Could not check, and why:**
- Reality figures quoted from memory, with no source reachable here: servo centring and play, thermal strength and size, compass offsets beside a motor, drag of a stopped propeller, hand sway, and the roll gust spectrum of MIL-F-8785C itself.
- The PX4 and JSBSim files are the copies D and C saved; I could not compare them against upstream.
- Whether a wing-tip strike at 8.5 m/s damages a foam glider (claim 4).
- The remaining gap between my rate and C's for the downwind throw at 4 m/s (34 against 20 %).
- Not rerun: E's `sched` and `seeds_x`, D's `probe_timing`, `probe_servo` and `probe_compass`, F's `probe_touchdown`. I measured the same quantities with my own probes instead.
- One of my runs (`c1_mil`, 3 min 11 s) went slightly over the three-minute guide.
