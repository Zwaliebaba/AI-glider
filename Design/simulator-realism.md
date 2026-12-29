# How realistic is the simulator

26 December 2026 · review run from [realism-review-prompt.md](../simulator/realism-review-prompt.md) on commit `b1a6712`

> **This is a record of 26 December 2026, not a description of the present simulator.** It judges commit `b1a6712`, from before the waypoints, the obstacles and the changes below. Its stage numbers and the EasyStar 3 as first aircraft belong to the plan of that day; the present one is the [project plan](glider-design.md).
>
> - **Changed since then:** R3, R4, R6, R7, R10, R18, R22, R23, R24 and R25. R1 and R2 in part: the radio-loss turn is tested on crooked, trimmed gliders, and sensors can also stick at one reading. The [simulator's README](../simulator/README.md) describes the result.
> - **Still open:** R5, R8, R9, R11 to R17, R19 to R21 and R26. Several of them need measurements of a real aircraft.

**The simulator integrates its equations correctly, but none of its 73 parameter values comes from a measurement, and five of the fourteen decisions that rest on it are not supported by it.** The five are the radio-loss fallback turn, the hands-off throw, surviving a sensor failure, the climb and power figures, and the 50 cm glider standing in for the Ranger 600.

Six specialists reviewed the code, each with programs run against the built libraries. Three verifiers then tried to break their 34 strongest claims with programs of their own. None fell as a whole. Twelve got a corrected number, six statements inside them were refuted, and two disagreements between specialists were settled. The numbers below are the verified ones. They describe how the model behaves; figures for real parts are mostly from memory, because the data sources could not be opened from here ([section 9](#9-open-points)).

## 1. Verdict

| Use | Verdict |
| --- | --- |
| Pilot practice | Fit for learning orientation, turns and circuits on the EasyStar 3. Misleading in four places: the picture (the glider is drawn up to five times too large and the horizon is out of view), the roll stick (the PC adds rudder that the real chain does not), power changes (no pitch or roll response, and the wrong sign for the EasyStar) and the stall (far too abrupt). |
| Software verification | The tests show that the software flies one exactly symmetric, perfectly calibrated airframe, thrown one way into a north wind. It is robust to mass, inertia, geometry, control power and thrust: 90 to 97% of drawn airframes pass. It is not shown for a sensor that sticks, for installation errors, for a wing that stalls earlier than assumed, or for the fallback outside still air. |
| Design numbers | Sink, glide ratio and stall speed repeat the assumptions of `sizing.py`. The climb is optimistic by up to a factor of two. The lateral behaviour of the 50 cm stand-in does not transfer to the Ranger 600. |

What is sound: the integration (fourth-order Runge-Kutta at 1 ms, position error of 10⁻¹⁰ m after 20 s), the attitude handling, the geometry and signs of the wing and tail panels, the drag at trim, the sensor rates, the estimator's rejection of jumps and outages, and the rescue from 50° of bank (1.8 to 3.6 m lost over 800 flights, against 15 m allowed).

**The cheapest gain is on the bench, not in the code.** About fifteen parameters carry 80% of the spread in every output, and nine of them can be measured today with a scale, a ruler, a protractor, a power meter and two strings ([section 7](#7-validation-plan)).

## 2. What can be trusted

A is adequate, C is adequate with a caveat, M is misleading, U is unknown, a dash means not used. R-numbers refer to [section 3](#3-what-to-change-in-order). The "lift limit" is the wing's largest lift coefficient, C_Lmax.

| Aspect | Pilot practice | Software verification | Design numbers |
| --- | --- | --- | --- |
| Flight model, pitch and speed | C: the elevator is far too sensitive (R21) | A over the drawn spread; U below the assumed lift limit (R13) | U: the drawing does not predict trim or static margin (R20) |
| Flight model, roll and yaw | C: the EasyStar's roll rate is about right, though roll damping and aileron power are both 1.7 times too high (R8) | M for the 50 cm rudder loop (R8); A for the EasyStar | M: the stand-in does not transfer (R14) |
| Stall and beyond | M (R7) | C: no test reaches the stall | U: the lift limit is unmeasured (R13) |
| Propulsion and energy | M (R3, R4) | C: the throttle integrator hides the thrust law; the climb at end of charge is on the edge (R3) | M for climb; flight time ±25% (R3, R11) |
| Atmosphere | C: no rising air, and calm is dead calm (R18) | C: one wind direction, no roll gust, no lift (R10, R18, R19) | A |
| Launch and landing | M: one perfect throw, and the flight ends at first touch (R5, R6) | M: fallback and throw are one flight each, and "landed" accepts a wing-tip strike (R1, R5, R6) | – |
| Inertial sensor | – | A; an offset jump of 2°/s goes unnoticed (R2) | – |
| GNSS | – | C: the delay is the same constant on both sides (R26) | – |
| Barometer | – | C: a stuck value goes unnoticed (R2) | – |
| Airspeed | C: a readout and stall warning the pilot will not have (R17) | M (R2, R10, R11) | M through flight time (R11) |
| Compass | – | A when calibrated, M as built (R12) | – |
| Servos and timing | A | C for the EasyStar; M for the 50 cm glider (R9); no centring error anywhere (R1) | – |
| Numerics | A | A, but a seed is a different flight on another compiler (R22) | A |
| Cockpit | M (R17, R23) | – | – |

## 3. What to change, in order

The order follows the effect on decisions and how soon the [project plan](glider-design.md) needs the answer. Stage 1 flies with the fallback, stage 4 is a gate of "100 simulated flights, including sensor failures", and the Ranger's motor is not yet chosen.

**First: fly the fallback as a population (R1).** The 1° rudder turn lands softly for one flight: exactly symmetric, surfaces exactly centred, still air. With 0.5° of twist between the wings, the 50 cm glider banks 14° at zero rudder, and with the fallback rudder 29° one way or −3° the other. The EasyStar then banks 46° and sinks at 2.8 m/s. One degree of rudder is 0.3 mm at the trailing edge, and the pilot's trim does not reach the fallback pulse. In 4 m/s of wind half the flights end in a dive.

**Second: let sensors fail the way they really do (R2).** Every fault in the simulator is a sensor that goes silent, or an airspeed tube that reads zero. An airspeed reading that sticks at its last value is never noticed: 10 to 13 of 20 flights go below 0.8 of cruise, which is the stall speed, and 5 to 7 reach the ground, with the autopilot status at READY throughout.

**Third: a propeller instead of a thrust dial (R3).** Thrust proportional to throttle makes the EasyStar fly level at 16% throttle where a propeller needs about 55%. Thrust never falls with battery voltage. And 0.75 N of static thrust through a 65 mm propeller needs 15 to 24 W, where the design allows about 11 W; with what 11 W gives, the climb is 1.0 to 1.7 m/s, not 2.3.

Source of new values: "none" means the change follows from geometry or from the repository's own constants; "bench" and "flight" mean a guess now and a measurement later (M-numbers in [section 7](#7-validation-plan)). AR is the wing's aspect ratio and C_L its lift coefficient.

| # | Finding | Change | New values, source | Effort | Decisions |
| --- | --- | --- | --- | --- | --- |
| **R1** | Fallback is proven on one flight | Twist between the wings, fin angle and a fixed offset per servo as airframe values. Fly the fallback test with both signs, rudder really at 0 to 2.5°, wind 0 to 4 m/s, entry from a climb and from a glide, 20 seeds. Report shares with the three outcomes of R6 | 0.5° twist, 1° fin, 0.5° per servo; bench | M | D1 |
| **R2** | A failed sensor is only silent or zero | `set_fault(sensor, kind, size)`: silent, stuck, scaled, offset jump, drift | Sizes are test choices | S | D9, D5 |
| **R3** | Thrust is `T0·throttle·(1 − V/V0)` at any state of charge | `T = T0·s·(s − V/V0)`, with `s` = throttle × rotation speed left at the present voltage; voltage from charge and current | Zero-thrust speed, cell curve and resistance, static thrust; bench, then M2 | M | D4, D10 |
| R4 | Thrust acts through the centre of gravity, without torque | Thrust line at its real height; reaction torque `Q = k·T` about the body axis | Height: ruler. `k`: 0.004 to 0.010 m for 65 mm; bench | S | D10, D13 |
| R5 | The throw is one flight at 1.27 times trim speed | Throw speed 1.05 to 1.1 times trim per airframe; release speed, pitch, bank and yaw rate drawn; 30 seeds | Spread of a real throw; flight M8 | S | D8, D13 |
| R6 | "Landed" accepts a wing-tip strike; "crashed" starts at a 0.2 m drop | Three outcomes: clean, rough, crash. Limits per airframe from energy, on ground speed, with "no tip first" for clean | Guess; flight (logged landings) | S | D1, D2, D8 |
| R7 | Lift falls 55% within 3° past the peak | Blend over 12° and hold at least 0.9 of the peak for the first degrees. This also removes the aileron reversal | Two guesses; flight M7 | S | D7, D11, D13 |
| R8 | Wing strips do not feel each other | Couple the strips through an influence matrix computed once from the planform; add the roll from sideslip of a lifting wing, `−(0.75/AR − 0.04)·C_L` per radian | None | M | D4, D6, D14 |
| R9 | No servo pulse period, no dead time | Hold the supervisor's output until the next 20 ms pulse, phase drawn per flight; servo dead time before the lag | 20 ms: none. Dead time 5 ms; bench | S | D4, D6 |
| R10 | Wind is always from the north, nose into it | Wind direction and launch heading as settings; a carrying phase before the throw | None | S | D5, D9 |
| R11 | Airspeed scale error is 1.5% | Scale as an installation value, drawn from −16% to 0 until measured; test bands on indicated speed | Bench (car run), flight M10 | S | D10, D5 |
| R12 | The compass is calibrated | Two settings: as built (offset 0.3 to 0.5 of the field) and calibrated (0.03) | Bench | S | D5 |
| R13 | One seed, one airframe, speed floors below the stall | Seeds and airframe draws in every scenario, verdict as a share; replace the speed floor by time spent below stall speed | Ranges of [section 6](#6-parameters) | M | D6, D9, D11 |
| R14 | The stand-in is not a Ranger | A Ranger model once one is measured. Until then, do not carry lateral results over | Bench, flight | M | D14 |
| R15 | No way from a flight log to the model | Parameter file per airframe, replay of logged controls, export in the log's format | None | M | all |
| R16 | `aircraft_test` checks the model against its own source | Call it a regression test. Validation is a measured glide | None | S | D3, D10 |
| R17 | The pilot's view zooms up to five times | Zoom of at most two, horizon kept in the picture, airspeed readout optional | None | S | D13 |
| R18 | The air never rises | Two named scenarios: uniform lift, and a drifting thermal | Guess; flight M9 | S | D2, D6 |
| R19 | One gust vector for the whole aircraft | A roll gust from the gust difference across the span; gusts that start at their steady level | Flight M9 | S | D6 |
| R20 | Downwash at the tail 4 to 20% too strong, wing lift slope 15% too high | Scale both, then re-solve the tail incidence. Correct the comment on the tail area | Flight M3 | S | D3, D12 |
| R21 | All surfaces travel 25° | Travel per surface and airframe | Bench | S | D13 |
| R22 | Defect: one seed is not one flight | See [section 4](#4-defects) | None | S | D6, D7, D9 |
| R23 | Defect: roll stick moves the rudder only on the PC | See section 4 | None | S | D13 |
| R24 | Defect: the estimator does not feel the touchdown | See section 4 | Slide friction; flight | S | D2 |
| R25 | Defect: slow motion without notice | See section 4 | None | S | D13 |
| R26 | GNSS delay is 120 ms on both sides | Draw 120 ± 60 ms per flight; first-order filter of 0.2 s on velocity | Flight (not verified) | S | D5 |

Notes on the rows that need one:

- **R8 is the largest verified error in the flight model, and it matters least for the aircraft that fly first.** Roll damping is too high by 1.95 (50 cm) and 1.67 (EasyStar); the dihedral effect is nearly right. For the 50 cm glider the ratio that sets the gain of the rudder-to-bank loop is therefore 1.67 times the model's. The loop's gain margin falls from 1.73 to about 0.9, and `autopilot_test` fails 77 to 152 checks, depending on how the coupling is written. `rudder_per_roll` of 0.125 to 0.15 passes on both models. But that loop belongs to a rudder-only aircraft that will not be built. The EasyStar's aileron loop passes in every variant. So: put the coupling in before the Ranger's settings are tuned.
- **R9.** The repository's own constants put the real boards 15 ms later than the simulator in the mean and 28 ms at most. The 50 cm loop misses its first band at 50 ms of extra delay, the EasyStar at none up to 240 ms. Servo dead time, the inertial chip's filter and the flight computer's step are unknown. R8 and R9 eat the same margin and were not run together.
- **R10.** Carried tail to wind and then thrown into it, the estimator writes the airspeed tube off for good in 3 to 8% of flights at 4 m/s and in more than half at 6 m/s. The 50 cm glider then flies at 1.9 times cruise speed while believing 6.9 m/s, with status READY. The remedy is in the estimator; the simulator only has to make the case flyable.
- **R11.** The plain square-root formula of `estimator.c` reads the chosen sensor 2 to 16% low, depending on the tubes (PX4 corrects for this). The glider then flies 1.22 times cruise and uses 21 to 35% more power. Reading too high would be the dangerous direction, and nothing found here produces it.
- **R18.** Height is steered with throttle only, and throttle reaches zero at 0.85 m/s of rising air. In 1.5 m/s of lift both gliders are about 40 m above their target after a minute. The 120 m limit is a rule, so this needs an answer in the software.

## 4. Defects

These are wrong whatever the aircraft does, and need no data.

- **R22, random numbers.** `noise3()` in `simulator/src/sensors.h` and two GNSS lines draw three numbers inside one argument list. The order is the compiler's choice, and `std::normal_distribution` differs between libraries. The same seed is 4.3 m apart after 10 s and 84 m after 60 s between g++ and clang++. Put the draws in separate statements and use a normal generator of our own on `std::mt19937`. Every seed then flies a new flight once; the tests still pass.
- **R23, roll stick.** `Transmitter::read()` adds the roll stick to the rudder, for both aircraft. The supervisor does not, and no document asks for a transmitter mix. On the EasyStar the simulated bank after one second is 34° against 25° through the real chain, and the sideslip the pilot would see is halved. Remove it for aircraft with ailerons.
- **R24, touchdown.** `check_ground()` stops the glider in 1 ms and the accelerometer clips at 16 g, so the estimator feels 0.15 m/s of the stop. One second later it still believes 5 to 8 m/s, it reports a sensor fault after 2 s and "landed" after 6 to 12 s. Let the ground decelerate the glider over a slide.
- **R25, frame time.** `run()` caps a frame at 0.05 s. Below 20 frames per second the flight runs in slow motion and nothing says so. Show a warning.

## 5. Decisions at risk

| | Decision | Verdict | Why |
| --- | --- | --- | --- |
| D1 | 1° of rudder circles down softly after radio loss | **Not established** | One flight (R1). Landed of 20 at 2 and 4 m/s of wind: 20 and 10 (50 cm), 13 and 9 (EasyStar). Entered from the test's climb, the EasyStar crashes from 25 m and lands from 40 m, in calm air. It fails from 2.5° of real rudder |
| D2 | The autopilot circles down to a soft landing | Holds, with caveats | The EasyStar touches wing tip first at 19° of bank in all 60 flights (R6). A thermal of 1.5 m/s and 40 m radius keeps the 50 cm glider up beyond 600 s in 2 of 5 flights (R18) |
| D3 | Tail area 0.0125 m², incidence 1.4° | Area holds, reason does not | With the incidence re-solved there is no dive down to 0.007 m². The real argument is the static margin: 0.154 chord, 0.088 at 0.008 m². The incidence depends on R20 |
| D4 | Controller settings | Partly | Cruise throttle 0.33 and 0.16 are artefacts of the thrust law; a propeller needs 0.71 and 0.56 (R3). `rudder_per_roll` 0.25 is unstable on the corrected wing (R8). The aileron limit of 0.4 is justified by an artefact and never reached (R7). The roll integrator can trim out 1.9° of rudder or 2.3° of aileron and no more (R1) |
| D5 | Estimator settings | Holds for calibrated sensors | Not for a tube that reads low (R11), a compass as built (R12), a tailwind before the throw (R10) or a stuck sensor (R2) |
| D6 | Holds height, speed and bank in 0 to 4 m/s | Holds for the EasyStar | 50 cm: fails on the corrected wing until retuned (R8); 45 ms of delay margin (R9); on the edge at end of charge (R3). Gusts 1.5 times stronger break a band in half the draws |
| D7 | Engage above 10 m; a rescue costs at most 15 m | **Holds** | 1.8 to 3.6 m over 800 flights; 2.3 to 3.9 m over the airframe spread; up to 5.9 m with the propeller law. Not shown for a lift limit of 0.7 to 0.8 |
| D8 | A hands-off throw lands softly | **Not established, either way** | One flight on an edge made by three choices without data: the 3° stall blend, the rule that 2 m/s of sink is a crash, and exact symmetry. 0.001° of bank or 0.1 m/s of wind turns it into a "crash" (R5, R6, R7) |
| D9 | A single sensor failure is survivable | **Contradicted** for sensors that keep talking | R2 |
| D10 | Climb 2 to 4 m/s; level at 15% motor; 41 to 64 min | Climb and throttle optimistic; flight time consistent | 1.0 to 1.7 m/s on 11 W and 65 mm; about 1.0 m/s at end of charge; hands off, the climb is an unstable balance (R3, R4). Flight time 42 to 66 min over the spread at 80% of the battery; a tube that reads low costs a sixth to a quarter (R11) |
| D11 | Speed stays above 0.6 of cruise; stall 5.1 against 6.4 m/s | At risk | 0.6 of cruise is below the stall at 0.8. Cruise over stall is 1.15 to 1.39 over the spread and below 1.2 in a quarter of 50 cm airframes; the lift limit carries 80% of that (R13) |
| D12 | Pilot guidance | Mostly holds | Full rudder to 45° of bank in 0.3 to 0.9 s (50 cm). "10% trim, 8 to 13 m/s" is 8 to 11 or 12 (R20). "Below 3 m/s" agrees with R1 |
| D13 | Launch and landing are learnt here | **Misleading in parts** | R17, R23, R4, R7, R5, R21 |
| D14 | The 50 cm glider stands in for the Ranger | Speed only | Stall speed, level power and flight time carry over within 4%. A Ranger-like wing with 5° of dihedral has a neutral spiral and banks 22° on 1° of rudder, against 10° (R14) |

## 6. Parameters

Of 73 values (the two airframes counted separately), none is measured on a built aircraft. Five are a maker's figure, 19 follow from the design or from `sizing.py`, 4 were tuned until the model behaved, 43 are estimates without a stated source and 2 are numerical choices. [Appendix C](#c-where-each-parameter-comes-from) lists them with a plausible range each.

Drawing all of them over those ranges (300 airframes, tail incidence re-solved to the nominal trim speed) gives the spread that every finding was ranked against. 5th, 50th and 95th percentile:

| Output | 50 cm glider | EasyStar 3 | Carried mainly by |
| --- | --- | --- | --- |
| Sink in the glide, m/s | 0.78 / 0.88 / 0.99 | 0.75 / 0.88 / 1.00 | Profile and body drag, span efficiency |
| Glide ratio | 5.9 / 6.6 / 7.5 | 8.1 / 9.2 / 10.8 | The same |
| Stall speed, m/s | 4.6 / 5.0 / 5.6 | 5.8 / 6.4 / 7.1 | Lift limit 71 to 80%, mass |
| Cruise over stall speed | 1.15 / 1.27 / 1.39 | 1.18 / 1.32 / 1.44 | The same |
| Static margin, chord | 0.08 / 0.17 / 0.29 | 0.05 / 0.13 / 0.22 | Downwash, balance point, lift slopes |
| Spiral root in the glide, 1/s (positive diverges) | −0.59 / −0.43 / −0.26 | −0.12 / −0.04 / +0.04 | Outer dihedral 73 to 89% |
| Bank on 1° of rudder | 6.9° / 10.1° / 14.1° | 9.7° / 16.5° / 28.0° | Control effectiveness, dihedral |
| Full-throttle climb, wings level, m/s | 1.3 / 2.2 / 3.1 | 2.7 / 4.0 / 4.9 | Static thrust, zero-thrust speed |
| Power in level cruise, W | 2.7 / 3.5 / 4.2 | 12.5 / 15.8 / 20.7 | Drive efficiency, avionics power |
| Flight time, whole battery, min | 52 / 65 / 82 | 69 / 89 / 117 | Drive efficiency, avionics power, battery |

Three things follow.

- **The drawing does not predict the trim.** Without re-solving the tail incidence, the neutral glide speed of the 50 cm glider spreads from 5.0 to 15.4 m/s. The wing's zero-lift angle, the downwash and three incidences each move it. A built aircraft will be trimmed by hand; the model must then be trimmed to it, not the other way round.
- **Under feedback the software is robust to the airframe, with one exception.** All checked scenarios pass for 91 to 95% of 50 cm airframes and 90 to 97% of EasyStars. That covers 64 of the 691 checks in `autopilot_test`. With the lift limit drawn 0.10 lower than assumed (0.70 to 0.80), 47% of 50 cm flights are lost. The lift limit of this wing is the most valuable single number to measure.
- **Over the world and sensor constants only 51 to 73% pass.** Gust strength above 1.25 times the model's and barometer wander above 2.4 times do it. Both bounds are judgement.

## 7. Validation plan

Stage 3 already asks that "our state estimate matches the logged flight, replayed on the PC". The same flights can identify the model. Details, rates and accuracies are in [appendix E](#e-validation-plan-in-detail).

**M0, on the bench, now for the EasyStar and for a Ranger as soon as one is bought:** mass and balance point; span, chords, tail areas, tail arm, dihedral and incidences, including the difference between the two wings; inertia about three axes on two strings; surface angle against pulse width in both directions, with dead band and play; servo step on video at 240 frames per second; static thrust, current and voltage against throttle; thrust-line height; a battery discharge at 1 A and 3 A; sensors at rest with the motor off and on; the compass through a full turn; the airspeed tube against GNSS on a bicycle.

| | Flight manoeuvre | Identifies |
| --- | --- | --- |
| M1 | Steady glides, motor off, at four or five trims, still air | Drag sum, span efficiency, trim curve, stopped-propeller drag |
| M2 | Throttle steps and climbs at 50, 75 and 100% | Thrust against throttle and speed, drive efficiency, pitch and roll with power |
| M3 | Elevator doublets at two speeds | Static margin, pitch damping, elevator power, downwash |
| M4 | Phugoid, hands off | Period and damping, against 6.5 s and 0.10 for the EasyStar |
| M5 | Rudder and aileron doublets | Roll damping (the check on R8), dihedral effect, fin, aileron power |
| M6 | Rudder held at 1°, 2° and 3°, motor off, from 60 m | Bank and sink per degree: the direct test of D1 |
| M7 | Stalls, wings level and at 20° of bank | Lift limit, wing drop, height lost |
| M8 | Twenty hands-off throws | Release speed, pitch and bank; the distribution behind D8 |
| M9 | Legs along and across a 2 to 4 m/s wind | Gust strength and time scale, wind profile |
| M10 | Circles at constant throttle | Airspeed scale, compass offsets, wind estimate |

M1, M4 and M7 need still air: thermal sink of 0.2 m/s is a quarter of what is being measured. The whole programme is about an hour of log. The records fit in 4.5 of the 6 kB/s that [small-glider.md](small-glider.md) allows, if motor current and voltage are logged. That page says two 16 MB chips hold about 40 minutes at 6 kB/s; 40 minutes at 6 kB/s is 14.4 MB, so one of the two numbers is off by a factor of two.

The simulator needs R15 for this: a parameter file, a replay of logged controls from a logged start state, an export in the log's format, and a fit of at most six parameters per manoeuvre that reports their uncertainty. **Accept the model when**, for manoeuvres left out of the fit, simulated and logged bank, pitch, airspeed and height agree within 5°, 3°, 0.5 m/s and 2 m over 10 s of replay, with every fitted value inside its range of appendix C, or the range corrected.

## 8. Leave alone

Sound as it is: the integrator and step size; the attitude quaternion; the 300 ms ramp of the throw, which the sensors feel; the sensor rates and the averaging of the inertial data; GNSS error sizes (three times as much changes no flown quantity); the handling of GNSS outages and jumps; a blocked airspeed tube reading zero, which is right for this flow-through chip; the 40 ms servo lag as a number (10, 80 or 150 ms cost no band); radio frame loss up to 60%; magnetic dip and declination; gust strength, which is not below the military low-altitude model and at 30 m is harder on the software.

Not worth modelling yet, with the number that says why:

- Air carried along by the wing: 5.8 g, and a third of the roll inertia. Both are inside the ±30% of the unmeasured inertia, and the two-string measurement includes them.
- Pitch inertia 1.1 to 2.1 times the model's: short period 27 to 18 rad/s, no verdict changes.
- Stopped-propeller drag: 6% more sink with 65 mm, inside the sink spread of −9 to +16%. Measure it with M1.
- Downwash lag, unsteady lift, cross inertia, body side force: no mode moves by more than the parameter spread.
- Air density ±2.5%, ground effect at most 2%.
- Sensor lever arm, gyro and accelerometer scale of ±2%, vibration tones up to 60 m/s², gyro drift of 0.3°/s per minute, a sensor clock 1% off: 0 of 15 flights change. With the accelerometer on a 4 g range the same tone fails all 15: check the setting.
- A swaying hand before the throw: 5° of attitude error for 10 s, no flight changes.
- Servo rate limit down to 60°/s, thrust that lags 0.15 s: nothing.
- Floating-point contraction and maths-library differences: centimetres after 60 s.

## 9. Open points

Settled between specialists:

- **Roll damping.** Lifting-line theory gave a uniform factor of 0.63 on all lateral wing loads and no test failure. A vortex lattice gave 0.51 on roll damping but 0.87 on the dihedral effect, because a lifting wing in sideslip has a rolling moment that strips and lifting line both lack. The verifier's own lattice sided with the second. With only half of that extra term the loop still fails 18 checks.
- **Battery.** The zero-thrust speed falls with voltage; scaling static thrust alone leaves 38% too much thrust at 7 m/s. The specialist's pair (thrust × 0.65, speed × 0.81) is the pessimistic corner; the central pair is 0.72 and 0.84.
- **Delay.** "60 ms more loses 4 of 5 flights" came from a counter that was not reset between seeds. No flight is lost; 4 of 15 miss a band.

Still open:

- Whether the 50 cm glider keeps its height in 4 m/s of wind at end of charge: yes with the central pair (2 failures), no with the pessimistic one (37). The cell and the motor decide.
- How much the corrected wing and the real control delays cost together. Each was run alone.
- Whether a tip strike at 8.5 m/s, or a 0.3 m drop, damages a foam glider. The landing shares in R1 and R5 mean little until that is known.
- The downwash at the tail: 0.80 to 0.96 of the model's per unit of lift, depending on where the wake lies.
- A downwind throw at 4 m/s loses the airspeed tube in 20% of flights in one probe and 34% in another.
- The ranges of appendix C are judgement. The headline shares of section 6 move with three of their bounds.

Not verified:

- **Real parts.** Post-stall lift of foam sections at these Reynolds numbers, propeller and motor data, servo centring and play, lithium cell voltage under load, thermal sizes and compass offsets are from memory. The university and maker sites refused the connection. Opened and used: the turbulence constants in JSBSim, the airspeed correction in PX4, and the GNSS delay and simulator settings of ArduPilot.
- **Windows.** The cockpit needs Direct3D 12 and was checked by reading and arithmetic only. MSVC was not run; that R22 applies there rests on the C++ standard and on the message of commit `10f782d`.
- **The lower half.** R26, parts of R4 and R21, and the "leave alone" list are specialists' results that no verifier attacked.
- The lattice has no body and no viscosity. A high wing on a pod adds dihedral effect, which would lower the margin of R8 further.

## Appendices

### A. Findings and how they fared

Specialists: A aerodynamics and propulsion, B flight dynamics, C atmosphere, ground and launch, D sensors, servos and links, E engine and cockpit, F validation and uncertainty. Verifiers: V1 took the claims of A and B, V2 those of C and D, V3 those of E and F. A verifier got the claim and the place in the code, not the specialist's argument, and wrote its own programs.

| # | From | Checked by | Result | What the check changed |
| --- | --- | --- | --- | --- |
| R1 | B2, C1, D-3, F2 | V1, V2, V3 | Confirmed | The calm result is one flight, not 20. The EasyStar's losses at 1 and 2 m/s come from the climb entry. The low-angle cells of the servo table are noise from the entry; the cliffs stand |
| R2 | D-1 | V2 | Confirmed, one number corrected | Barometer stuck: an unbounded drift of 50 to 70 m on both gliders (was 112 m and 34 m). A gyro jump of 0.5°/s costs under 3° |
| R3 | A2, A5, A6, D-5, F10 | V1 | Confirmed, scaling corrected | End of charge: thrust × 0.72 (0.68 to 0.80), zero-thrust speed × 0.84 (0.81 to 0.88); was 0.65 and 0.81. "2 of 5 flights lost" happens in the test's scripted climb, not under the autopilot. Scaling thrust alone (D-5) is refuted |
| R4 | A7, A8, B5, F5 | V1 | Confirmed | Rudder for a straight climb 0.8 to 3.2° (was 2 to 3°) |
| R5 | B4, C2, C8, E1, F1 | V3 | Confirmed | The edge is sharper than claimed, and made by the stall blend, the 2 m/s rule and symmetry |
| R6 | C4 | V2, V3 | Confirmed | The 50 cm glider lands 1° below its own tip threshold. The EasyStar's fallback landing is tip-first too |
| R7 | A3, A9, B1, E1 | V1 | Confirmed | Roll-off +101 and +70 per second (were +109 and +72 to +77). The aileron limit is touched in two rescues, in the fourth digit |
| R8 | A1, B3 | V1 | A1 confirmed; the uniform factor of B3 refuted | Failures 77 to 152 (was 60). EasyStar fallback bank 17.4° (B3: 22.1°); its glide spiral root −0.069 per second (B3: +0.004) |
| R9 | D-6, E2 | V2 | Confirmed; one count of E2 refuted | No flight lost at +60 ms. Bank scatter +12 to +17% with the known board timing (was +17 to +19%) |
| R10 | C5 | V2 | Confirmed, number corrected | Downwind throw at 4 m/s: 19 to 34 of 100 (was 1 to 2 of 20, a lucky draw) |
| R11 | D-2 | V2 | Confirmed | 1.22 of cruise and +21% and +35% of power (were 1.18, +18%, +31%). The band failures need a sensor that reads high, which this mechanism does not give |
| R12 | D-4 | V2 | Confirmed, reworded | At an offset of 0.3 the estimator marks the compass "not ok" internally; only the status stays READY |
| R13 | C6, E4, F3, F4 | V2, V3 | Confirmed, reworded | No nominal flight goes below stall speed; the floors could not detect one. The Monte Carlo covers 64 of 691 checks and moves with three range bounds |
| R14 | B9, F6 | V3 | Confirmed | Glide ratio (+18%) and full-throttle power (+23%) do not carry over either |
| R15 | F7 | V3 | Confirmed | An open-loop replay is a short new program; a closed-loop replay and parameter loading need changes |
| R16 | F8 | V3 | Confirmed, number corrected | 5 to 9% (50 cm) and 15 to 18% (EasyStar) of drawn airframes pass every band of `aircraft_test` |
| R17 | E5 | V3 | Confirmed by arithmetic | The factor depends on the screen: 3.5 on a 14 inch laptop, 5.6 on 27 inch. True scale would be 13 pixels at 80 m |
| R18 | C3 | V2 | Confirmed, number corrected | 37 m and 44 m after 60 s (the specialist's figures were after 75 s). Fly-away in 2 of 5, none with a 1.0 m/s core or a 25 m radius |
| R19 | C6, C7, C9 | V2 | Confirmed | `autopilot_test` passes under the military gust model only without the roll gust |
| R20 | A4, F9 | V1 | Corrected | 0.80 to 0.96 of the model's downwash per unit of lift (was 0.72); the effect is half as large. F9 confirmed |
| R21 | B6 | V1 in part | Not attacked as a whole | The wing reaches its lift limit at 7.9% and 10% of back stick |
| R22 | E3 | V3 | Confirmed | Sequencing the draws makes g++ and clang++ agree to nine decimals |
| R23 | E6 | V3 | Confirmed | 25.3° and 34.1° (were 26.2° and 35.4°) |
| R24 | D-10 | V2 | Confirmed, number corrected | "Sensor fault" after 2.0 s (was 5 s) |
| R25 | E7 | V3 | Confirmed by reading | |
| R26 | D-7 | Not attacked | | |

**R1 in numbers.** Steady state after 60 s of fixed rudder, model as it is:

| Rudder | 50 cm: bank, sink | EasyStar: bank, sink |
| --- | --- | --- |
| 0.5° | 4.8° | |
| 1° | 9.7°, 0.89 m/s | 15.7°, 0.97 m/s |
| 2° | 21.0° | 24.9° |
| 3° | 37.0°, 1.59 m/s | |
| 4° | 58.2°, 3.57 m/s | 40.1°, 2.12 m/s |
| 5° | 68.8°, 6.04 m/s | 47.2° |

Landed of 20 at 0, 1, 2, 3 and 4 m/s of wind, by the simulator's own rule. The calm column is one flight.

| Entry into the fallback | 50 cm | EasyStar |
| --- | --- | --- |
| As in `flight_test`, out of a climb | 20 / 20 / 20 / 17 / 10 | 20 / 17 / 13 / 11 / 9 |
| From a settled glide | 20 / 20 / 20 / 17 / 9 | 20 / 20 / 20 / 16 / 7 |

Landed of 15 (wind 0, 2 and 4 m/s, five seeds) by the angle at which the surface really stands, 50 cm / EasyStar:

| Real surface angle | Entry as in the test | From a settled glide |
| --- | --- | --- |
| Rudder 0° | 13 / 1 | 12 / 11 |
| Rudder 1.0°, as commanded | 13 / 13 | 11 / 13 |
| Rudder 2.0° | 14 / 9 | 14 / 9 |
| Rudder 2.5° | 12 / 1 | 15 / 1 |
| Rudder 3.0° | 1 / 0 | 9 / 1 |
| Elevator 1° nose-up | 10 / 3 | 8 / 9 |
| Elevator 2° nose-up | 1 / 0 | 7 / 5 |

Asymmetry, steady bank of the 50 cm glider: 0.5° of twist between the wings gives ±14.0° at zero rudder (±8.1° on the corrected wing of R8); a fin 1° off gives ∓18.7° (∓21.8°). The autopilot absorbs a fixed 2° of rudder (50 cm) or 1° of aileron (EasyStar); at 3° and 2° it fails 10 and 12 of 15 flights.

**R2 in numbers.** `broken_sensor`, 2 m/s of wind, 20 seeds, 120 s after the fault, 50 cm / EasyStar:

| Fault | Noticed | Consequence |
| --- | --- | --- |
| Airspeed repeats its last reading | 0 of 20 | Below 0.8 of cruise in 12 to 13 / 10 to 12; bank beyond 45° in 4 to 5 / 4; on the ground 5 / 6 to 7 |
| Airspeed pressure × 1.5 | 0 of 20 | Below 0.8 of cruise in 20 / 19 |
| Barometer stuck | 0 of 20 | Height drifts 50 to 70 m; on the ground 4 to 6 / 2 to 3 |
| Roll-gyro offset jumps by 2°/s | 0 of 20 | Attitude error up to 12.4° / 10.7° |
| GNSS repeats its last fix (not re-checked) | 0 of 20 / 2 of 20 | Attitude error up to 7.6° / 8.3° |
| The simulator's own faults | 20 of 20 | 0 to 2 flights more than without a fault miss a band |

**R3 and R4 in numbers.**

| | 50 cm | EasyStar |
| --- | --- | --- |
| Throttle for level cruise: model, propeller law | 0.31, 0.71 | 0.16, 0.56 |
| Thrust at 10% throttle and cruise speed: model, propeller law | +0.04 N, −0.03 N | +0.50 N, −0.23 N |
| Full-throttle climb, wings level, full charge | 2.27 m/s | 4.58 m/s |
| The same at end of charge (0.72, 0.84) | 1.02 m/s | |
| The same on 11.1 W through 65 mm (0.45 to 0.61 N static) | 0.99 to 1.67 m/s | |
| Spiral root in that climb | +0.40 per s | +0.76 per s |
| Hands off from 1° of bank: climb, bank | 1.30 m/s, 37° | 0.3 m/s, 53° |
| Thrust line 5 to 10 cm above the centre of gravity: hands-off speed at full throttle | | 11.9 to 13.9 m/s (model: 7.0) |

`autopilot_test` failures: propeller law 2; end of charge at the central pair 2; at the pessimistic pair 37, all on the 50 cm glider in 4 m/s of wind.

**R8 in numbers.**

| | 50 cm: model, lattice | EasyStar: model, lattice |
| --- | --- | --- |
| Roll damping, C_lp | −0.729, −0.373 | −0.810, −0.482 |
| Dihedral effect of the whole aircraft at glide lift, C_lβ | −0.272, −0.245 | −0.157, −0.149 |
| Roll time constant | 21 ms, 38 ms | 30 ms, 50 ms |
| Gain margin of the bank loop | 1.73, 0.85 to 0.91 | |
| `autopilot_test` failures | 0, 77 to 152 | 0, 0 |
| Bank on 1° of rudder | 9.7°, 10.7° | 15.7°, 17.4° |

The wing's dihedral effect from the lattice is −0.130 − 0.122·C_L (50 cm) and −0.092 − 0.071·C_L (EasyStar) per radian. The second term is the one that strips and lifting-line theory lack; it shrinks as the glider flies faster.

### B. Model card

The lead's reading of the code at commit `b1a6712`, given to every agent as the common starting point.


**Flight model, `sim/src/aircraft.c`.** State: position p and velocity v in earth axes, attitude quaternion q (body to earth, rotation matrix R), body rates ω, battery energy used.

For each panel i with quarter-chord position r_i, unit normal n_i (direction of positive lift), area S_i, chord c_i and incidence i_i:

- Local air velocity in body axes: V_i = Rᵀ(v − w) + ω × r_i, with w the wind. Forward part u = V_i·x̂, normal part w_n = V_i·n_i. Spanwise flow is ignored. Dynamic pressure force q_i = ½ρ(u² + w_n²)S_i.
- α_i = atan2(−w_n, u) + i_i, plus for the outer half of each wing ±0.35·δ_a (EasyStar only), for the horizontal tail −(ε + 0.55·δ_e) with ε = 2·C̄_L,wing/(π·AR_wing), for the fin −0.55·δ_r. Deflections are limited to ±25°.
- C_L = (1 − s)·clamp(a(α − α₀), ±C_Lmax) + s·clamp(1.1 sin 2α, ±0.8), with s = clamp((|a(α − α₀)| − C_Lmax)/(a·3°), 0, 1).
- C_D = c_d0·sqrt(50 000/max(Re, 10 000)) + k·C_L² + s·1.8 sin²α, with Re = ρ·|V_i|·c_i/μ and k = 1/(π·AR·e).
- a = 2π/(1 + 2/AR). Wing: α₀ = −4°, e = 0.85, c_m = −0.08 about the quarter chord, six panels per half, the inner three at the inner dihedral and the outer three at the outer dihedral. Horizontal tail: AR 4.0, fin: AR 1.8; both C_Lmax 0.8, c_d0 0.025, e = 0.8, α₀ = 0, c_m = 0. Horizontal tail at (−l_t, 0, 0), fin at (−l_t, 0, −0.05 m).
- Panel force: lift q_i·C_L along (n_i·u − x̂·w_n)/|V_i|, drag q_i·C_D against (x̂·u + n_i·w_n)/|V_i|. Moment: r_i × F_i + q_i·c_i·c_m·(x̂ × n_i).
- Body: F = −½ρ·|V|·V·A_body at the centre of gravity. Thrust: T = T₀·throttle·max(0, 1 − |V|/V₀) along x̂ through the centre of gravity.
- Power: P = T·(V/2 + sqrt(V²/4 + T/(2ρA_disc)))/η + P_avionics.
- Motion: m·v̇ = R·F + m·g·ẑ; I·ω̇ = M − ω × Iω with a diagonal I; q̇ = ½·q⊗ω. Classic RK4 with controls and wind held over the step, quaternion normalised after the step. Step 1 ms in the simulator, 2 ms in `aircraft_test`.

| Parameter | 50 cm glider | EasyStar 3 |
| --- | --- | --- |
| Mass, kg | 0.081 | 0.76 |
| I_xx, I_yy, I_zz, kg m² | 0.00038, 0.00031, 0.00067 | 0.032, 0.037, 0.065 |
| Span, chord, m | 0.50, 0.11 | 1.366, 0.205 |
| Dihedral inner, outer | 4°, 16° | 4°, 8° |
| Wing incidence, tail incidence | 2°, 1.4° | 2°, 1.4° |
| Wing quarter chord ahead of centre of gravity, m | 0.006 | 0.020 |
| C_Lmax, wing c_d0 at Re 50 000 | 0.95, 0.028 | 1.0, 0.028 |
| Body drag area, m² | 0.00088 | 0.00504 |
| Aileron effectiveness | 0 | 0.35 |
| Tail arm, m | 0.25 | 0.55 |
| Horizontal tail, fin area, m² | 0.0125, 0.0044 | 0.045, 0.020 |
| Static thrust N, zero-thrust speed m/s | 0.75, 13 | 8.0, 22 |
| Propeller diameter m, drive efficiency | 0.10, 0.48 | 0.178, 0.60 |
| Avionics power, W | 1.35 | 1.35 |
| Battery, Wh (in `flight.cpp`) | 3.7 | 24.4 |

Baseline: the 50 cm glider with neutral controls settles at 5.90 m/s and 0.855 m/s of sink.

**World, `simulator/src/flight.cpp` and `sensors.cpp`.** One clock in steps of 1 ms. Order within a step: gusts, board-to-board link, supervisor, servos, airframe (or the throw), ground check, sensors.

- Wind: w = (−W·ln(max(h, 0.5)/0.03)/ln(10/0.03), 0, 0) + g. Each gust component: g ← g − g·Δt/2 s + σ·sqrt(2Δt/2 s)·N(0,1), with σ = 0.20·W, 0.20·W, 0.08·W for north, east, down.
- Throw: for 0.3 s the velocity rises linearly to w + R·(7.5, 0, 0) at 3° nose up; attitude fixed, rates zero, no aerodynamics. Start height 1.8 m.
- Servos: δ̇ = (δ_cmd − δ)/0.04 s, with δ_cmd = (pulse − 1500)/500·25°. Throttle = (pulse − 1000)/1000, applied at once, zero when the battery is empty.
- Rates: radio frames 50 Hz, supervisor 200 Hz, autopilot frames 100 Hz, supervisor status 50 Hz, inertial sensor 200 Hz (mean of five 1 kHz samples), GNSS 10 Hz delivered 120 ms late, barometer, airspeed and compass 50 Hz.
- Inertial sensor: specific force from the difference of successive velocities, clipped at ±16 g; constant offsets per seed (gyro 0.5°/s, accelerometer 0.15 m/s², one standard deviation); white noise 0.05 + 0.5·throttle m/s² and 0.1 + 0.6·throttle °/s per 200 Hz sample.
- GNSS: position plus a wander (1.2, 1.2, 2.5 m; 60 s) plus 0.2 m white; velocity plus 0.08, 0.08, 0.15 m/s white.
- Barometer: 101 325 Pa + z·ρg + wander (8 Pa, 300 s) + 1.5 Pa white. Airspeed tube: ½ρ·max(0, u)·|V|·(1 + 3%) + 0.3 Pa offset + 0.5 Pa white. Compass: Rᵀ·(unit field, dip 67°, declination 2.5°) + 0.02 offset + 0.03·throttle on x and z + 0.01 white.
- Faults: one sensor at a time is silent; a failed airspeed tube reads zero.
- Ground: the flight ends when one of five points (nose, belly, tail, both wing tips) reaches the ground. "Landed" if sink < 2 m/s, airspeed < 10 m/s, |bank| < 35° and pitch > −25°, else "crashed".
- The supervisor always sees a 5.0 V supply.

**Cockpit, `simulator/src/main.cpp`, `transmitter.cpp`, `scene.cpp`.** Each frame advances the flight by the measured frame time, capped at 0.05 s, and presents with vertical sync. The sticks are read once per frame through DirectInput, or from the keyboard, where a key moves the stick 35% of the way at 2.5 per second. The roll stick is added to the rudder, for both airframes (R23). The pilot's view stands at the launch point and narrows its field of view with distance (tan of half the vertical angle = clamp(4/distance, 0.05, 0.55)); the chase view follows 1.9 m behind. No sound.

**Software under test.** `flight/src/estimator.c` is a 17-state error-state Kalman filter (position, velocity, attitude, gyro bias, accelerometer bias, horizontal wind) at 200 Hz with scalar updates, a 5-sigma gate, and a no-sideslip pseudo-measurement above 4 m/s. `flight/src/control.c` holds speed with pitch, height and energy with throttle, and bank with rudder (and aileron on the EasyStar) through rate loops scaled with 1/V². `supervisor/` decides between pilot, autopilot and fallback.

### C. Where each parameter comes from

Origin: **M** measured on a built aircraft, **K** maker's figure, **D** derived from the design or from `sizing.py`, **E** estimated without a stated source, **T** tuned until the model behaved. Count over the 73 values (airframes counted separately): M 0; K 5; D 19; T 4; E 43; numerical choices 2.

#### C.1 Airframe parameters (`sim/src/aircraft.c:16-77`)

| Parameter | 50 cm | EasyStar | Origin (50 cm; EasyStar) | Plausible range (50 cm; EasyStar) and reason | Bench now |
|---|---|---|---|---|---|
| Mass, kg | 0.081 | 0.76 | D; K ("700 g and 60 g of our boards") | 0.075 to 0.088; 0.70 to 0.85. Glue, battery, wiring | yes |
| Inertia Ixx, Iyy, Izz, kg m² | 3.8e-4, 3.1e-4, 6.7e-4 | 0.032, 0.037, 0.065 | E | ±30%. No derivation in the repository | yes, pendulum |
| Span, m | 0.50 | 1.366 | D; K | ±1%; ±0.5% | yes |
| Chord, m | 0.11 | 0.205 | D; K ("28 dm²") | ±3% | yes |
| Inner and outer dihedral | 4°, 16° | 4°, 8° | D; E | 2.5 to 5.5 and 12 to 20; 2 to 6 and 5 to 11. Foam bends and sets | yes |
| Wing incidence | 2° | 2° | E | 1 to 3° | yes |
| Wing ahead of centre of gravity, m | 0.006 | 0.020 | E | 0.001 to 0.011; 0.010 to 0.030. About ±5% of the chord | yes |
| C_Lmax | 0.95 | 1.0 | E (same as `sizing.py`) | 0.80 to 1.15; 0.90 to 1.25. Low Reynolds number, unknown section | no, M7 |
| Wing profile drag at Re 50 000 | 0.028 | 0.028 | D ("midway between the sizing script's cases") | 0.022 to 0.035, the script's two cases | no, M1 |
| Body drag area, m² | 0.016 · 0.055 | 0.018 · 0.28 | D; E | 0.00066 to 0.00110; 0.0035 to 0.0076 | no, M1 |
| Aileron effectiveness | none | 0.35 | E | 0.25 to 0.50 | no, M5 |
| Tail arm, m | 0.25 | 0.55 | D; E | ±3% | yes |
| Horizontal tail area, m² | 0.0125 | 0.045 | T ("with less ... a dive"); E | 0.0121 to 0.0129; 0.038 to 0.052 | yes |
| Vertical tail area, m² | 0.0044 | 0.020 | E | ±3%; 0.017 to 0.023 | yes |
| Tail incidence | 1.4° | 1.4° | T ("trims near 5.9 / 8 m/s") | 0.4 to 2.4° as built; -2.4 to +3.6° needed for the nominal trim over the spread | yes, then M1 |
| Control effectiveness (elevator, rudder) | 0.55 | 0.55 | E | 0.40 to 0.70. Flap theory for 30 to 40% chord, less with gaps | no, M3, M5 |
| Largest deflection | 25° | 25° | E ("Both gliders reach 25 degrees") | 20 to 30; 12 to 28. Horn geometry | yes |
| Static thrust, N | 0.75 | 8.0 | E; D from K ("150 W, 14 A") | 0.60 to 0.90; 5.5 to 9.0 | yes, scale |
| Zero-thrust speed, m/s | 13 | 22 | E | 10 to 16; 17 to 27. Pitch speed | partly, M2 |
| Propeller diameter, m | 0.10 | 0.178 | D; K | not drawn (the Ranger has 65 mm) | yes |
| Drive efficiency | 0.48 | 0.60 | T (climb power inside the script's 7 to 10 W); E | 0.35 to 0.60; 0.45 to 0.70 | yes, at rest |
| Avionics power, W | 1.35 | 1.35 | D (0.6 + 0.75 in `sizing.py`) | 1.0 to 2.0; 1.0 to 2.5 | yes |

#### C.2 Constants inside the flight model (`sim/src/aircraft.c:79-157`, `:202`)

| Constant | Value | Origin | Plausible range and reason |
|---|---|---|---|
| Lift slope | 2π / (1 + 2 / AR) | D | wing 0.85 to 1.05 times, tail 0.75 to 1.10, fin 0.75 to 1.25 |
| Tail aspect ratios | 4.0 and 1.8 | E | inside the slope factors |
| Wing zero-lift angle | -4° | E | -5.5 to -2.5° |
| Wing pitching moment | -0.08 | E | -0.11 to -0.04 |
| Oswald factor | 0.85 wing, 0.8 tail | E (same as `sizing.py`) | 0.70 to 0.95 |
| Tail C_Lmax and profile drag | 0.8, 0.025 | E | 0.60 to 0.95; 0.018 to 0.040 |
| Reynolds scaling of profile drag | (50 000 / Re)^0.5, floor at 10 000 | D | exponent 0.3 to 0.7 |
| Stall blend | 3° into 1.1 sin 2α clipped at 0.8; drag 1.8 sin² α | E | blend 2 to 8°, plate gain 1.0 to 1.6 |
| Downwash at the tail | 2 C_L / (π AR) | D (far-wake value) | 0.6 to 1.2 times |
| Fin height above the axis | 0.05 m for both airframes | E | not drawn; one value for two sizes |
| Wing panels, aileron span | 12, outer half | numerical choice | not drawn |
| Thrust law | T0 · throttle · (1 - V / V0), no torque, no offset | E | see R3 |

#### C.3 World (`simulator/src/flight.cpp`)

| Constant | Value | Origin | Plausible range and reason |
|---|---|---|---|
| Launch speed, throw time, launch pitch | 7.5 m/s, 300 ms, 3° | E | 5.5 to 9.0 m/s. One value for two airframes (R5) |
| Servo lag | 0.04 s, first order, no rate limit, no dead band | E | 0.02 to 0.10 s |
| Pulse to deflection | 500 µs for the largest deflection | E | see largest deflection |
| Fallback rudder pulse | 1520 µs (supervisor default 1511) | D | 0.8 to 1.2° at 20 to 30° of travel |
| Battery energy, Wh | 3.7 and 24.4 | D | 3.3 to 4.2; 22 to 25.5 |
| Wind profile | logarithmic, roughness 0.03 m | D | roughness 0.01 to 0.1 m; not drawn |
| Gusts | time constant 2 s; 0.20, 0.20, 0.08 of the mean wind | E | 0.5 to 1.75 times; 1 to 6 s |
| Ground rule | sink < 2 m/s, airspeed < 10 m/s, bank < 35°, pitch > -25° | E | not drawn. 10 m/s is 1.69 times trim for the 50 cm glider, 1.23 times for the EasyStar |
| Step, loop periods, supply | 1 ms; 20, 5, 10, 20 ms; 5.0 V | design choice | not drawn |

#### C.4 Sensors (`simulator/src/sensors.cpp`)

| Constant | Value | Origin | Plausible range |
|---|---|---|---|
| Gyro offset and noise | 0.5 °/s; 0.1 + 0.6 · throttle °/s | E | offset 0.5 to 3 times, noise 0.5 to 4 times |
| Accelerometer offset and noise | 0.15 m/s²; 0.05 + 0.5 · throttle m/s² | E | same factors |
| Compass offset, noise, motor field | 0.02, 0.01, 0.03 · throttle of the field | E | 0.5 to 5 times |
| Magnetic dip and declination | 67°, 2.5° | D | not drawn |
| Airspeed scale error, offset, noise | 3%, 0.3 Pa, 0.5 Pa | E | 0.5 to 3 times |
| Barometer noise and wander | 1.5 Pa; 8 Pa over 300 s | E | 0.5 to 3 times |
| GNSS rate, delay | 10 Hz, 120 ms | E | 60 to 300 ms |
| GNSS wander, noise, velocity noise | 1.2 and 2.5 m over 60 s; 0.2 m; 0.08 and 0.15 m/s | E | 0.5 to 2.5 times |
| Accelerometer range | 16 g | K | not drawn |

The ranges are the uncertainty specialist's judgement. The verifier found three bounds that set the headline shares of section 6: the lower bound of the lift limit (thin wings at these Reynolds numbers can sit at 0.7 to 0.8), the upper bound of gust strength (twice the nominal is ordinary over trees), and the upper bound of barometer wander. The tail ranges of the 50 cm glider are narrow for a stand-in, but widening them to ±15% moved nothing.

### D. Spread and sensitivity

300 draws per airframe, uniform over the ranges of appendix C, tail incidence re-solved to the nominal trim speed. p5, p50 and p95 are the 5th, 50th and 95th percentile. A verifier's 150 independent draws agree within sampling error.

| Observable | Unit | 50 cm nominal | p5 | p50 | p95 | EasyStar nominal | p5 | p50 | p95 |
|---|---|---|---|---|---|---|---|---|---|
| Trim speed, neutral controls (fixed by the re-trim) | m/s | 5.90 | 5.90 | 5.90 | 5.90 | 8.16 | 8.16 | 8.16 | 8.16 |
| Sink rate in that glide | m/s | 0.855 | 0.781 | 0.882 | 0.993 | 0.829 | 0.751 | 0.880 | 1.002 |
| Glide ratio | | 6.83 | 5.86 | 6.62 | 7.49 | 9.79 | 8.08 | 9.22 | 10.83 |
| Stall speed (C_Lmax of the trimmed aircraft) | m/s | 5.10 | 4.62 | 5.03 | 5.57 | 6.61 | 5.84 | 6.38 | 7.11 |
| Trim speed over stall speed | | 1.158 | 1.060 | 1.173 | 1.279 | 1.234 | 1.147 | 1.279 | 1.399 |
| Controller cruise speed over stall speed | | 1.255 | 1.149 | 1.272 | 1.386 | 1.270 | 1.181 | 1.316 | 1.438 |
| Static margin | chord | 0.152 | 0.075 | 0.174 | 0.286 | 0.112 | 0.045 | 0.127 | 0.220 |
| Phugoid period | s | 4.22 | 3.52 | 3.93 | 5.16 | 6.49 | 5.21 | 6.00 | 8.47 |
| Phugoid damping ratio | | 0.149 | 0.129 | 0.147 | 0.192 | 0.105 | 0.068 | 0.099 | 0.179 |
| Short-period natural frequency | rad/s | 26.7 | 21.5 | 26.6 | 33.5 | 10.6 | 8.1 | 10.4 | 12.9 |
| Short-period damping ratio | | 0.94 | 0.78 | 0.90 | 1.03 | 0.83 | 0.72 | 0.80 | 0.92 |
| Dutch-roll period | s | 0.61 | 0.53 | 0.61 | 0.69 | 1.33 | 1.14 | 1.32 | 1.54 |
| Dutch-roll damping ratio | | 0.261 | 0.220 | 0.265 | 0.313 | 0.225 | 0.196 | 0.232 | 0.268 |
| Roll time constant | s | 0.021 | 0.016 | 0.022 | 0.029 | 0.030 | 0.023 | 0.032 | 0.041 |
| Spiral root, glide (positive diverges) | 1/s | -0.437 | -0.588 | -0.429 | -0.264 | -0.050 | -0.116 | -0.044 | +0.036 |
| Spiral root, level cruise | 1/s | -0.244 | -0.381 | -0.231 | -0.086 | +0.046 | -0.017 | +0.061 | +0.135 |
| Spiral root, full-throttle climb | 1/s | +0.401 | +0.103 | +0.411 | +0.790 | +0.756 | +0.437 | +0.634 | +0.890 |
| Bank after 60 s of 1° rudder | deg | 9.7 | 6.9 | 10.1 | 14.1 | 15.7 | 9.7 | 16.5 | 28.0 |
| Airspeed after 60 s of 1° rudder | m/s | 6.06 | 5.97 | 6.05 | 6.21 | 8.90 | 8.44 | 8.93 | 10.07 |
| Bank after 60 s of 5° rudder | deg | 68.8 | 46.1 | 65.5 | 78.1 | 47.2 | 35.1 | 46.1 | 59.3 |
| Airspeed after 60 s of 5° rudder | m/s | 13.9 | 8.5 | 12.1 | 18.4 | 14.3 | 11.0 | 13.1 | 23.5 |
| Smallest whole rudder angle that ends in a spiral dive | deg | 4 | 3 | 4 | 6 | 4 | 3 | 5 | 8 |
| Full rudder: time to 45° of bank | s | 0.38 | 0.32 | 0.52 | 0.87 | 2.12 | 1.59 | 3.15 | 5.84 |
| Glide speed with 2° of down elevator | m/s | 7.53 | 6.44 | 7.01 | 11.71 | 11.35 | 9.12 | 10.18 | 19.28 |
| Glide speed with 10% of down elevator travel | m/s | 8.24 | 6.55 | 7.36 | 12.97 | 13.15 | 8.81 | 10.04 | 17.54 |
| Pitch acceleration per radian of elevator | rad/s² | 495 | 292 | 463 | 735 | 63 | 39 | 58 | 93 |
| Yaw acceleration per radian of rudder | rad/s² | 57.2 | 35.5 | 58.9 | 85.0 | 11.3 | 7.4 | 11.0 | 17.5 |
| Steady roll rate per radian of aileron | 1/s | none | | | | 4.68 | 3.55 | 4.95 | 6.52 |
| Full-throttle climb, wings level | m/s | 2.27 | 1.30 | 2.20 | 3.09 | 4.58 | 2.74 | 4.03 | 4.88 |
| Electrical power in that climb | W | 8.7 | 6.2 | 9.1 | 12.9 | 124.9 | 74.3 | 115.9 | 168.1 |
| Full throttle, hands off from 1° of bank: climb at 30 to 40 s | m/s | 1.30 | 0.51 | 1.12 | 1.82 | 0.32 | -0.50 | 0.13 | 1.02 |
| Full throttle, hands off from 1° of bank: bank at 40 s | deg | 36.6 | 13.8 | 39.9 | 53.0 | 53.1 | 36.5 | 54.4 | 64.2 |
| Throttle for level flight at cruise speed | | 0.312 | 0.247 | 0.324 | 0.473 | 0.156 | 0.135 | 0.186 | 0.262 |
| Electrical power, level at cruise speed | W | 3.14 | 2.68 | 3.46 | 4.24 | 13.78 | 12.51 | 15.78 | 20.65 |
| Endurance, level at cruise speed, whole battery | min | 71 | 52 | 65 | 82 | 106 | 69 | 89 | 117 |

Shares over the same draws: spiral mode unstable in the glide 0.3% (50 cm) and 19% (EasyStar); in level cruise 0% and 89%; in the full-throttle climb 99% and 97%. Cruise below 1.2 times stall speed: 24% and 8%. Endurance uses the whole battery; at the sizing script's usable share of 0.80 it is 56 min nominal for the 50 cm glider.

Closed-loop observables over the airframe spread (150 draws, test seeds; nominal, then p5 / p50 / p95):

| Observable | 50 cm | EasyStar |
|---|---|---|
| Rescue: height lost, m (band 15) | 2.4 to 2.6; 2.3 / 2.7 / 3.4 | 2.5; 2.3 / 3.2 / 3.9 |
| Rescue: largest bank after 4 s, deg (band 20 to 40) | 32.7; 31.2 / 33.2 / 35.0 | 32.2; 31.8 / 32.9 / 34.3 |
| Radio loss with autopilot: touchdown sink, m/s | 1.06; 0.88 / 1.25 / 1.57 | 1.12; 0.62 / 0.96 / 1.37 |
| Level hold, 4 m/s: lowest speed, share of cruise | 0.838; 0.826 / 0.845 / 0.871 | 0.863; 0.845 / 0.863 / 0.872 |
| Level hold, calm: mean throttle | 0.301; 0.228 / 0.313 / 0.455 | 0.152; 0.129 / 0.182 / 0.250 |
| Scripted climb: height after 20 s, m | 29.2; 17.2 / 28.7 / 40.2 | 60.2; 38.0 / 54.9 / 78.9 |
| Fallback, calm: mean sink, m/s | 0.90; 0.82 / 0.92 / 1.01 | 1.08; 0.86 / 1.02 / 1.33 |
| Fallback, 4 m/s: touchdown sink, m/s | 0.71; 0.61 / 1.49 / 4.21 | 1.54; 0.63 / 2.01 / 7.28 |
| Hands-off throw, calm: touchdown sink, m/s (limit 2.0) | 1.62; 1.37 / 1.64 / 2.37 | 1.62; 1.36 / 1.70 / 1.90 |

#### Which parameters carry the spread

First-order share from the one-at-a-time swing over each range (trimmed variant), confirmed by a rank regression on the 300 draws.

| Observable | 50 cm | EasyStar |
|---|---|---|
| Stall speed and both stall margins | C_Lmax 80%, mass 15% | C_Lmax 71 to 74%, mass 23 to 26% |
| Sink and glide ratio | wing profile drag 32%, Oswald 27%, tail profile drag 18%, body drag 11% | body drag 48%, wing profile drag 17%, Oswald 14%, Reynolds exponent 10% |
| Static margin | downwash 51%, wing lift slope 23%, centre of gravity 15%, tail lift slope 8% | centre of gravity 27%, downwash 26%, wing lift slope 21%, tail lift slope 13% |
| Speed with 2° of down elevator | downwash 58%, centre of gravity 20%, control effectiveness 10% | centre of gravity 90% (one-sided), downwash 5% |
| Phugoid period | downwash 52%, centre of gravity 25%, wing lift slope 18% | centre of gravity 46%, downwash 26%, wing lift slope 16% |
| Short-period frequency | Iyy 50%, downwash 24%, tail lift slope 19% | Iyy 44%, tail lift slope 22%, tail area 16% |
| Dutch-roll period | fin lift slope 58%, Ixx 24%, Iyy 16% | fin lift slope 49%, Iyy 19%, fin area 17%, Ixx 14% |
| Roll time constant | Ixx 86%, wing lift slope 12% | Ixx 87%, wing lift slope 12% |
| Spiral root, glide and level | outer dihedral 85 to 89% | outer dihedral 73 to 78% |
| Spiral root, full-throttle climb | static thrust 41%, zero-thrust speed 31%, outer dihedral 20% | static thrust 64%, zero-thrust speed 18%, mass 10% |
| Bank at 1° of rudder | control effectiveness 67%, outer dihedral 15%, fin lift slope 6% | outer dihedral 33%, wing lift slope 22%, mass 12%, control effectiveness 11% |
| Smallest rudder angle for a spiral dive | control effectiveness 44%, downwash 44%, centre of gravity 11% | control effectiveness 47%, centre of gravity 21% |
| Full rudder: time to 45° | control effectiveness 40%, outer dihedral 20%, largest deflection 18% | largest deflection 60%, outer dihedral 22%, control effectiveness 16% |
| Climb rate, wings level | static thrust 49%, zero-thrust speed 43%, mass 7% | static thrust 69%, zero-thrust speed 19%, mass 12% |
| Climb power | drive efficiency 38%, static thrust 33%, zero-thrust speed 27% | static thrust 53%, drive efficiency 31%, zero-thrust speed 16% |
| Level throttle | zero-thrust speed 56%, static thrust 31% | static thrust 59%, zero-thrust speed 19%, body drag 10% |
| Level power | drive efficiency 45%, avionics power 43% | drive efficiency 58%, body drag 17% |
| Endurance | drive efficiency 34%, avionics power 33%, battery energy 22% | drive efficiency 50%, body drag 17%, battery energy 7% |
| Roll rate per aileron | none | aileron effectiveness 100% |

The parameters that matter, about fifteen: C_Lmax, mass, centre of gravity, downwash factor, the lift slopes of wing, tail and fin, control effectiveness, surface travel, outer dihedral, static thrust, zero-thrust speed, drive efficiency, avionics power, battery energy, the drag sum (wing profile, body, tail, Oswald factor), and the roll and pitch inertia. Bench-measurable now (nine): mass, centre of gravity, dihedral, surface travel, static thrust, drive efficiency at rest, avionics power, battery energy, inertia. Flight only: C_Lmax, downwash, the lift slopes, control effectiveness, zero-thrust speed, the drag sum.

### E. Validation plan in detail

Stage 3 logs while the pilot flies. The budget is the one in `Design/small-glider.md:77`: about 40 minutes at 6 kB/s. (That line is ambiguous: 6 kB/s for 40 minutes is 14.4 MB, which fits one 16 MB chip, not two.)

#### E.1 What can be measured now, without flying (M0)

| Quantity | Method | Accuracy to aim for | Parameter |
|---|---|---|---|
| Mass, balance point | scale, balance on an edge | 1 g, 2 mm | mass, wing ahead of centre of gravity |
| Span, chords, tail areas, tail arm, dihedral, incidences | ruler, inclinometer, photograph on a grid | 1 mm, 0.2° | geometry, wing and tail incidence |
| Inertia about three axes | two-string pendulum, 20 swings each, battery in | 5 to 10% (the air swinging with a light wing adds a few per cent) | Ixx, Iyy, Izz |
| Surface angle against pulse width, both directions, and at the fallback pulse | protractor or photograph at seven pulse widths | 0.5° | largest deflection, fallback angle, dead band |
| Servo step response | 240 frames per second video of a step | 10 ms | servo lag, rate limit |
| Static thrust, current, voltage against throttle | scale and power meter at ten settings | 5% | static thrust, throttle map, drive efficiency at rest |
| Avionics power | supply current with the motor off | 5% | avionics power |
| Battery energy | discharge at cruise power to the cut-off | 3% | battery energy, usable share |
| Sensors at rest, motor off and on | 10-minute log on the bench | | noise, offsets, barometer wander, motor field on the compass, vibration |
| Airspeed tube | car or bicycle run against GNSS, both directions | 0.3 m/s | scale and offset |
| GNSS delay | same run: lag of GNSS speed behind integrated acceleration | 20 ms | GNSS delay |
| Hand glides over grass | video from the side | 0.5 m/s | first trim, launch speed |

All of this applies to the Ranger 600 as soon as it is bought, and to the EasyStar.

#### E.2 Flight manoeuvres

| | Manoeuvre | Length and repeats | Identifies | Method |
|---|---|---|---|---|
| M1 | Steady glides, motor off, at 4 to 5 elevator trims, both directions, still air | 20 to 30 s, 10 per trim | drag sum and Oswald factor (polar); elevator angle against speed gives static margin over elevator power; neutral trim speed | regression of sink over speed against C_L²; trim curve |
| M2 | Throttle steps from level flight, then levelled climbs at 50, 75 and 100% | 10 s, 5 each | thrust against throttle and speed (static thrust, zero-thrust speed, map), drive efficiency, pitch change with power, bank growth hands off | energy balance with the polar of M1; current and voltage |
| M3 | Elevator doublets or 3-2-1-1 at two speeds | pulse 0.12 to 0.25 s (50 cm), 0.3 to 0.6 s (EasyStar); 5 each | static margin, pitch damping, elevator power (control effectiveness, tail lift slope, downwash) | output-error fit of the longitudinal model with the logged elevator replayed; inertia from M0 |
| M4 | Phugoid: speed offset, then hands off | 3 to 4 periods, 15 to 25 s, 3 times | period and damping; cross-check of the glide ratio | compare with 4.2 s and 0.15 (50 cm), 6.5 s and 0.10 (EasyStar) |
| M5 | Rudder doublets, and aileron doublets where fitted, at two speeds | pulse 0.3 s (50 cm), 0.6 s (EasyStar); 5 each | Dutch-roll period and damping (fin lift slope), rudder power, dihedral effect, roll damping, aileron effectiveness | output-error fit of the lateral model |
| M6 | Rudder offsets of 1, 2 and 3° held, motor off; repeated at cruise power | 30 s each, 3 times, from at least 60 m | steady bank and speed per degree: the direct check of D1; spiral root with power | compare with the table of R1 in appendix A |
| M7 | Stalls, motor off, decelerating about 0.3 m/s per second, wings level and at 20° of bank | 5 each | C_Lmax, wing drop, height lost | lowest steady airspeed, corrected with M10 |
| M8 | Hands-off throws, motor off, sticks neutral, varied effort | 20 | launch speed, pitch and bank at release, touchdown sink: the distribution behind D8 | statistics; replay from the logged release state |
| M9 | Level legs along and across 2 to 4 m/s of wind, anemometer on the field | 60 s, 6 legs | gust standard deviation and time scale, wind profile | airspeed minus ground speed; spectrum |
| M10 | Box pattern or circles at constant throttle | 2 minutes | airspeed scale and offset in flight, wind estimate, compass calibration | least squares on the wind triangle |

Total log time is about 50 to 60 minutes, so two memory fills over four to six flights. M1, M4 and M7 need still air (early morning or evening, wind under 1 m/s): thermal sink of 0.2 m/s is a quarter of the sink rate to be measured.

#### E.3 Signals, rates and accuracy inside 6 kB/s

| Record | Rate | Content | Bytes per s (with 2 bytes of framing) |
|---|---|---|---|
| Inertial | 200 Hz (the estimator period of 5 ms) | gyro and accelerometer, 6 × 16 bit | 2800 |
| Commands and mode | 50 Hz | three servo pulses, motor pulse, mode | 550 |
| Airspeed | 50 Hz | differential pressure, 16 bit | 200 |
| Barometer | 25 Hz | pressure 32 bit, temperature 16 bit | 200 |
| Compass | 10 Hz | 3 × 16 bit | 80 |
| GNSS | 10 Hz | position, velocity, time, accuracy, 26 bytes | 280 |
| Battery | 10 Hz | voltage and current | 60 |
| Estimator | 10 Hz | attitude, velocity, position, wind, flags, 30 bytes | 320 |
| **Total** | | | **about 4500 of 6000** |

The remaining 1500 bytes per second allow commands at 100 Hz for the doublet flights (the short period of the 50 cm glider is 4.2 Hz, so a timing error of 10 ms is 15° of phase). Needed accuracy: airspeed 0.3 m/s (about 1 Pa of offset at 5.5 m/s, where the dynamic pressure is 18 Pa); surface angle 0.5° from the bench calibration (the bank changes 10° per degree of rudder); attitude 1 to 2°; battery current 5%. Motor current and voltage must be logged, otherwise M2 gives no efficiency.

#### E.4 What the simulator needs

1. A parameter file for each airframe with all rows of appendix C, and the two nominal sets as files.
2. A replay program: initial state from the log, logged servo pulses and throttle through the servo model, optional logged wind.
3. An export of true state, sensor values and controls in the log's record format, for both airframes.
4. The estimator and controller run on a logged sensor stream on the PC, compared with the logged estimator records.
5. A fitting harness: output-error cost over manoeuvre segments, Gauss-Newton on at most six parameters per manoeuvre type, parameter covariance reported.
6. A robustness target that flies the scenarios over draws from the fitted covariance (R13).

Proposed acceptance for a validated model: for manoeuvres not used in the fit, simulated and measured bank, pitch, airspeed and height agree within 5°, 3°, 0.5 m/s and 2 m over 10 s of replay; the fitted parameters lie inside the ranges of appendix C, or the range is corrected.

### F. Probes and sources

**Probes.** No number in this report comes from reading alone where it could be run. The programs are in [simulator/realism-review-probes](../simulator/realism-review-probes/README.md): one folder per specialist (`A` to `F`) and per verifier (`V1` to `V3`), each with a `report.md` that lists every command and the output relied on. Raw outputs and the third-party files that were opened are left out. The README there says how to run one; one probe from each verifier's folder was re-run from that copy and gave the reported numbers.

The tests were built once, outside the repository, and all four passed (`aircraft_test`, the supervisor test, `flight_test`, `autopilot_test`). A probe links against those libraries:

```
# against the flight model alone
gcc -std=c17 -O2 -Isim/include probe.c build/sim/libglider_sim.a -lm -o probe

# against a whole flight: wind, sensors, supervisor and autopilot
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include probe.cpp \
  build/simulator/libglider_flight.a build/sim/libglider_sim.a \
  build/supervisor/libsupervisor_logic.a build/flight/libflight_software.a -lm -o probe
```

Where the model itself had to change (a coupled wing, a fault kind, a delay), the agent patched a copy of the source file and first showed that the unpatched copy reproduces the repository's test output byte for byte.

| Folder | Start with | What it holds |
| --- | --- | --- |
| `V1` | `aircraft_v.c`, `v1_vlm.py`, `q02_bankloop.py` | A copy of the flight model with switches for every flight-model finding; the vortex lattice and lifting line; the gain margin of the bank loop |
| `V2` | `src/`, `c1_fallback.cpp`, `c7_faults.cpp`, `c10_delay.cpp` | Patched world and sensor models; fallback in wind, fault kinds, delays, the military gust model |
| `V3` | `c1_patched`, `c2/`, `f6/` | The throw, the compiler comparison, a rerun of the Monte Carlo |
| `A` | `vlm.py`, `p07_prop.c` | Lattice, polars, propeller law, variants |
| `B` | `p02_modes.py`, `p10_sensitivity.py` | Linearisation and modes, asymmetry |
| `C` | `fallback_wind.cpp`, `tailwind.cpp` | Wind, launch, ground |
| `D` | `src/inject.h`, `probe_*.cpp` | Every sensor and servo error as a switch |
| `E` | `run_repro.sh`, `delay.cpp` | Reproducibility, scheduling, camera |
| `F` | `params.py`, `ol.c`, `cl.cpp` | Ranges, the 300 open-loop and 150 closed-loop draws |

Known flaw in a probe: `E/delay.cpp` does not reset its largest-bank variable between seeds, which produced the refuted "4 of 5 flights lost".

**Sources.** "Opened" means the file was fetched and read during the review. Everything else is from memory and unverified.

| Source | Used for | Status |
| --- | --- | --- |
| JSBSim, `FGWinds.cpp` | Constants of the low-altitude turbulence model of MIL-F-8785C | Opened |
| TurbSim source | Vertical gust spectra | Opened |
| PX4, `airspeed.cpp`, `calc_IAS_corrected` | Pressure loss of the SDP3x in probe and tubes | Opened |
| ArduPilot: simulator settings, `AP_GPS_UBLOX` `get_lag`, vibration notes | Fault kinds, the 0.12 s GNSS delay, vibration levels | Opened |
| MIL-F-8785C itself, including its roll-gust spectrum | R19 | From memory |
| Vortex-lattice and lifting-line theory | R8, R20 | Own implementations, two independent ones for the lattice |
| USAF DATCOM, sections on roll from sideslip and on downwash | Cross-check of R8 and R20 | From memory |
| Low-speed aerofoil measurements (University of Illinois), flat-plate data (Hoerner) | Post-stall lift, R7 | From memory; the site refused the connection |
| NeuralFoil, a learned stand-in for XFoil | Section polars, R7 | Installed and run by specialist A |
| Propeller measurements (University of Illinois) | Thrust law, propeller torque, R3 and R4 | From memory |
| Thermal model of Allen; convective scaling of vertical gusts | R18 | From memory |
| Lithium cell voltage under load; small-servo centring, dead band and play; compass offsets beside a motor | R1, R3, R12 | From memory |
| Datasheets of the u-blox MAX-M10S and the Sensirion SDP31 | R11, R26 | Not opened; the sites refused the connection |

**How the review ran.** One lead built the code, read it into the model card of appendix B and listed the fourteen decisions. Six specialists worked in parallel from one brief each and returned findings in a fixed form with their probes. The lead sent the 34 strongest claims to three verifiers, without the specialists' reasoning. Each verifier read the code, wrote its own probe, checked the size against the parameter spread and looked for harm in the proposed change. What a verifier corrected is in appendix A; what stayed open is in section 9.
