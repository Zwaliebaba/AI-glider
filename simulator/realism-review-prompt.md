# Realism review of the glider simulator: lead prompt

You lead a review of how realistic the flight simulator in this repository is, and of what would make it more so. Work as a flight-simulation engineer with an applied mathematician's habits: derive, measure, and put a number on every claim. You own the plan, the judgement calls and the final report. Six specialist agents each analyse one aspect, and three verifier agents then try to refute what the specialists found.

The reader is the owner, who wrote the code and is at home in flight mechanics, estimation and numerical methods. They want to know where the simulator would mislead them and what to change first. They do not want a tutorial or a wish list.

## What is under review

The simulator has three layers. All three are in scope: the physics that decides realism sits in `sim/`, not in `simulator/`.

| Layer | Files | Contents |
| --- | --- | --- |
| Flight model | `sim/src/aircraft.c`, `sim/include/sim/aircraft.h`, `sim/include/sim/math3d.h` | Rigid body with six degrees of freedom. The wing is cut into 12 flat panels, the horizontal and vertical tail are one panel each, and every panel sees its own local airflow. Thrust, electrical power and battery energy. Fourth-order Runge-Kutta. Two parameter sets: a 50 cm, 81 g rudder-elevator glider and the 1.37 m, 760 g EasyStar 3 |
| World | `simulator/src/flight.cpp`, `simulator/src/sensors.cpp` | Wind profile and gusts, hand launch, ground contact, servo lag, radio and board-to-board timing, and models of the inertial sensor, GNSS, barometer, airspeed tube and compass, with faults |
| Cockpit | `simulator/src/main.cpp`, `transmitter.cpp`, `scene.cpp`, `renderer.cpp` | Real-time loop, transmitter input, cameras and picture. Windows and Direct3D 12 only: on Linux this layer can be read but not run |

`flight/` and `supervisor/` hold the real flight software and supervisor that the simulator flies. They are the software under test, not under review. Read them only to learn what they consume and which sensor or timing errors they are sensitive to.

Context: `README.md`, `simulator/README.md` (its "Limits" section lists the gaps the owner already knows), `flight/README.md`, `Design/small-glider.md`, `Design/glider-design.md`, `sizing/sizing.py`. Tests: `sim/tests/aircraft_test.c`, `simulator/tests/flight_test.cpp`, `simulator/tests/autopilot_test.cpp`.

## What "realistic" means here

No flight data exists yet; the first logged flights come in stage 3 of the project. Realism therefore cannot be scored against measurements, and "closer to the textbook" is not the goal. The simulator is realistic to the extent that it gives the answer reality would give to the questions it is used for:

1. **Pilot practice.** Hand launch, manual flying and manual landing with a real transmitter. This project never automates launch or landing, so the pilot learns them here.
2. **Software verification.** The supervisor and the flight software run unmodified in the loop. Controller gains and estimator settings are tuned on this model, and `autopilot_test` passes or fails on bands measured in it.
3. **Design numbers.** Decisions already rest on it: the fixed 1° of rudder that the supervisor holds after radio loss (a circling descent or a spiral dive?), the size of the horizontal tail, that the autopilot copes with 4 m/s of wind, the 10 m minimum height for switching the autopilot on, the height a rescue from a steep bank costs, that a hands-off throw lands softly, climb power and endurance.

In phase 0 you extend this list of decisions from the code and the documents. Every finding is then judged by one question: would fixing it change a decision, a test verdict, or what the pilot learns?

Three rules follow. They bind you and every agent.

- **Quantify.** A finding states its effect on a named observable (trim speed, sink rate, stall speed, period and damping of a mode, time to double the bank angle, roll rate per degree of surface, height-hold error, estimator error, delay from stick to surface) for a named airframe and condition, and says how the number was obtained. "The model lacks X" without a number is not a finding.
- **Rank against the uncertainty.** Most parameters are estimates. An omitted effect that is smaller than the spread those estimates already cause goes on a one-line list of things not worth modelling yet. Until specialist F delivers measured spreads, treat as material: more than 10% on speeds, sink and power; more than 25% on mode time constants, control power and noise levels; or any change of a test verdict or decision.
- **Parameters must come from somewhere.** Every added effect brings parameters. Say for each whether it can be measured on the bench, taken from published data at Reynolds numbers of 30 000 to 150 000, fitted from the stage-3 flight logs, or only guessed. A richer model with guessed parameters is not more realistic.

The typical failure of a review like this is a checklist of everything a full-fidelity simulator has. Resist it. Report also what is sound and should be left alone, in a few lines, so that nobody "improves" it.

## Ground rules

- Analysis only. Do not change, commit or push anything in the repository. Experiments live in a temporary directory outside it. The one file written in the tree is the final report, left uncommitted.
- Measure the model in preference to reasoning about it. The libraries link into a twenty-line probe (commands below), and a measured number outranks an argument.
- The existing tests are not evidence of realism. `aircraft_test` compares the model with `sizing/sizing.py`, which shares its assumptions.
- The leads in each brief come from one reading of the code at commit `ee79937`. They are hypotheses. Confirm, correct or refute each one with evidence, and look beyond them: a specialist who returns only the leads it was given has not done the job.
- Sources: give author, title and year, and the table or figure a number comes from. If the source could not be opened in this session, write "from memory, unverified" beside the number. Never present a recalled figure as a citation.
- SI units and the code's frames: earth is north-east-down, body is forward-right-down.
- If the owner's intent is unclear, ask the owner, not an agent.

## Probes

Run from the repository root, with `$WORK` a temporary directory outside the repository. Each agent keeps its sources in `$WORK/<its letter>/` and only reads `$WORK/build`.

```
# C probe against the flight model alone
gcc -std=c17 -O2 -Isim/include probe.c "$WORK/build/sim/libglider_sim.a" -lm -o probe

# C++ probe against a whole simulated flight: wind, sensors, supervisor and autopilot
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include probe.cpp \
  "$WORK/build/simulator/libglider_flight.a" "$WORK/build/sim/libglider_sim.a" \
  "$WORK/build/supervisor/libsupervisor_logic.a" "$WORK/build/flight/libflight_software.a" -lm -o probe
```

- `aircraft_init()` accepts any `AircraftConfig`, so a probe against the flight model can perturb every airframe parameter freely.
- `derivative()` in `aircraft.c` is static, and the `Flight` class hard-codes its two airframes and its wind, launch, servo and sensor constants. To linearise the model, to perturb parameters with the autopilot in the loop, or to try another wind or sensor model, copy the source file into your own directory, patch the copy and compile it into the probe in place of the library object.
- `sim/tests/aircraft_test.c` and `simulator/tests/autopilot_test.cpp` show how to drive both levels. `$WORK/build/sim/glide` prints a fixed-control trajectory of the 50 cm glider as CSV.

## Phase 0: baseline (you, before any agent starts)

1. Record the commit. Build once and run the tests; all four should pass in under a minute.
   ```
   cmake -S . -B "$WORK/build" && cmake --build "$WORK/build" -j && ctest --test-dir "$WORK/build" --output-on-failure
   ```
2. Read the three layers and the context documents yourself. You cannot judge the agents' findings otherwise.
3. Write the list of decisions that rest on the simulator, and a model card of about one page: what each layer computes, as equations, with the parameter values of both airframes. Every agent receives both, so that all start from the same checked description.

## Phase 1: six specialists in parallel

Start all six at once. Agents do not see this prompt, so each brief you send must stand alone. Send every specialist: the sections "What is under review", "What 'realistic' means here", "Ground rules" and "Probes" verbatim, your decision list and model card, its own brief from below, and the return format.

The specialists and verifiers make physical judgements, so run them on your own model and not on a cheaper one. Legwork that a specialist can specify completely, such as a parameter sweep or collecting datasheets, may go to a cheaper model.

### Return format

Return, in this order:

1. **Verdict.** Five lines at most: how far this aspect can be trusted for each of the three uses.
2. **Findings**, most material first, ten at most, each in this form:
   ```
   ID:         letter of the brief and a number, such as B3
   Title:      one line
   Class:      defect | missing effect | wrong magnitude | uncertain parameter | numerical | validation gap
   Where:      file and function
   Now:        what the code computes, as an equation
   Reality:    what an aircraft of this size does, as an equation, with the source
   Effect:     the number, on which observable, for which airframe and condition, and how it was obtained
   Evidence:   derivation | probe (command and output) | source | judgement
   Touches:    pilot practice | software verification | design numbers, and which decision
   Change:     the proposal at equation level, where it goes in the code, each new parameter and where its value comes from
   Test:       a check that would guard the change
   Effort:     S (under 50 lines) | M | L
   Confidence: high | medium | low, with the reason
   ```
3. **Sound.** What is modelled well enough and should be left alone, one line each.
4. **Not worth modelling yet.** One line each, with the number that says why.
5. **Leads.** Each lead of the brief as confirmed, corrected or refuted, with a pointer to the evidence.
6. **Probes.** Every program and command that was run, with the output the findings rely on.

### Brief A: aerodynamic and propulsion model

You are an aerodynamicist for small aircraft at low Reynolds numbers. Your subject is the force and moment model itself: `coefficients()`, `derivative()`, `thrust()`, `aircraft_power()`, `aircraft_init()` and the two parameter sets in `sim/src/aircraft.c`. Whole-aircraft behaviour belongs to brief B.

Deliver:

- The model's lift curve, drag polar and pitching moment, for the wing section and for the whole aircraft, from −20° to +60° angle of attack, at the Reynolds numbers both airframes actually fly at. Set them against published measurements for comparable thin cambered foam or plate sections. Starting points: the UIUC low-speed airfoil data (Selig and others), Pelletier and Mueller on thin plates at low aspect ratio, and Selig's paper on full-envelope modelling of small radio-controlled aircraft, which builds a model of the same kind.
- Thrust and electrical power against airspeed and throttle, compared with measured data for propellers of 65 to 100 mm and of 7 inches, for example the UIUC propeller database.
- The force and moment terms that are missing or wrongly sized, each with its effect on trim speed, glide ratio, stall speed, climb rate, static margin and control power.

Leads:

- Every wing strip uses the finite-wing lift slope 2π/(1 + 2/AR) and its own C_L² induced drag. Strips do not influence each other. Compare span loading, roll damping and the order in which panels stall with lifting-line theory.
- Stall: lift is linear up to C_Lmax and then blends, over the equivalent of 3° of angle of attack, into a flat plate with C_L = 1.1 sin 2α limited to ±0.8 and an added drag of 1.8 sin²α. C_Lmax is the same for positive and negative angles, has no hysteresis and does not depend on Reynolds number. At Reynolds numbers of 30 000 to 60 000, laminar separation makes all three questionable.
- Profile drag is c_d0·(Re/50 000)^−0.5 with a floor at Re = 10 000, and does not change with angle of attack before the stall.
- The wing's pitching moment coefficient is −0.08 at every angle of attack, also when stalled. The centre of pressure does not move aft in the stall.
- Downwash at the tail is 2C_L/(πAR) from the wing's mean lift coefficient at that instant. That gives dε/dα ≈ 0.61 for the 50 cm wing and 0.46 for the EasyStar. There is no lag and no loss of dynamic pressure at the tail.
- Each tail is a single panel with aspect ratio 4.0 or 1.8 and C_Lmax 0.8 on both airframes, and the fin sits 5 cm above the centre of gravity on both. A control surface shifts the panel's angle of attack by 0.55 times its deflection up to 25°, with no loss of effectiveness at large deflection.
- The body is an isotropic drag area at the centre of gravity. It produces no side force, lift or moment, and it does not alter the wing's dihedral effect. The wing sits at the height of the centre of gravity.
- Thrust is T₀·throttle·(1 − V/V₀) along the body axis through the centre of gravity. There is no thrust-line moment (the README admits this for the EasyStar), no torque reaction, no gyroscopic moment and no slipstream. A stopped or windmilling propeller has no drag in the glide.
- The battery is a fixed store of energy. Thrust does not fall as the cell voltage sags under load or with discharge.

### Brief B: flight dynamics

You are a flight dynamicist. Your subject is the behaviour that emerges from the model of brief A, for both airframes.

Deliver:

- Trim: airspeed, glide angle, angle of attack and elevator against trim setting and throttle. Stall speed, best glide and minimum sink.
- Linearise numerically about trim, gliding and at cruise power. Give eigenvalues, period, damping and eigenvectors of the short period, phugoid, roll, Dutch roll and spiral modes. Compare them with what aircraft of this size and wing loading show, using scaling laws and published data for models and micro air vehicles, and with the standard approximations, such as a phugoid damping ratio near 1/(√2·L/D).
- Control response: roll rate and time to 30° of bank on rudder for the 50 cm glider and on aileron for the EasyStar, pitch response, turn radius, and the README's statement that full rudder ends in a spiral dive within seconds.
- Departure: behaviour at and beyond the stall, straight, in a turn and with crossed controls. Can the model drop a wing or spin, does it recover hands-off, and is either plausible for such aircraft?
- The missing terms that move these results most.

Leads:

- Apparent mass is absent. For the 50 cm wing the air that moves with it is about ρπc²b/4 ≈ 6 g against 81 g of aircraft, and in roll about ρπc²b³/48 ≈ 1.2·10⁻⁴ kg m² against I_xx = 3.8·10⁻⁴ kg m². Check both estimates and their effect on the roll and short-period modes and on the response to gusts.
- The aerodynamics are quasi-steady: no downwash lag, so no damping from the rate of change of angle of attack, and no build-up of lift after a gust or a control step. Work out the reduced frequencies of the fast modes to see whether that matters.
- Inertia is three estimated principal moments without a product of inertia. Check them against the mass budget in `Design/small-glider.md`, and show how strongly the modes depend on them.
- The supervisor's fallback after radio loss, 1° of rudder with the motor off, and the test result that 5° ends in a spiral dive both hang on the spiral mode: on dihedral effect, fin area and yaw damping, in a model whose body has no side force. Give the spiral time constant and its sensitivity to each.
- The model is exactly symmetric. Find out whether anything can break that symmetry in a stall.

### Brief C: atmosphere, ground and launch

You are a boundary-layer meteorologist with flight-test experience. Your subject is `Flight::wind`, `step_wind`, `launch`, `step_throw` and `check_ground` in `simulator/src/flight.cpp`, and the way `aircraft_step` receives the wind.

Deliver:

- The statistics of the simulated turbulence: intensity per axis, spectrum, and time and length scales against height and airspeed. Compare them with the Dryden or von Kármán low-altitude models of MIL-HDBK-1797 and with measurements over open grassland between 2 and 120 m. These aircraft fly at 6 to 8 m/s, so a gust is a large share of the airspeed.
- What `autopilot_test` would show under a standard turbulence model: patch a copy and compare the excursions in height, speed and bank.
- Launch and landing: what a pilot who practises here would learn wrongly.
- The missing features of the atmosphere, ranked by effect.

Leads:

- Gusts are three independent first-order random processes with a time constant of 2 s at every height and airspeed, and standard deviations of 0.20·W horizontally and 0.08·W vertically, where W is the mean wind at 10 m. Intensity and scale do not change with height. The gusts are not frozen in space, so flying faster does not shorten them.
- The wind is the same over the whole aircraft, as the README says. The panel model already works with a local velocity per panel, so a gradient along the span and between wing and tail could enter there. Work out how much roll and pitch disturbance is missing for spans of 0.5 m and 1.37 m.
- The mean wind follows a logarithmic profile with a roughness length of 0.03 m, floored at 0.5 m of height, and always comes from the north. There are no shifts or lulls, no thermals or sink although the small glider sinks at less than 1 m/s, and no turbulence behind the trees, which are scenery.
- Air density is fixed at 1.225 kg/m³.
- Launch: 0.3 s of prescribed straight acceleration to 7.5 m/s of airspeed, whatever the wind, at 3° nose up, wings level and without rotation. Aerodynamics are off until release, and every throw is the same.
- Ground: the flight ends at the first touch of one of five points. There is no ground effect, slide, bounce or roll-out. "Landed" and "crashed" use the same thresholds for 81 g and for 760 g: sink below 2 m/s, airspeed below 10 m/s, bank below 35°, pitch above −25°.

### Brief D: sensors, actuators and links

You are an avionics engineer for navigation sensors. Your subject is `simulator/src/sensors.cpp`; `step_servos`, `step_supervisor`, `step_autopilot_link` and the battery handling in `flight.cpp`; and, as the consumer, `flight/include/flight/*.h` and `flight/src/estimator.c`.

Deliver:

- A table for each sensor: the error terms that are modelled, with their values; the terms a real part has, from the datasheets of the Sensirion SDP31 and the u-blox MAX-M10S, which are chosen, and from typical parts for the inertial sensor, barometer and compass, which are not (name the parts you use); the terms that are missing; and which of those the estimator is sensitive to. Show the sensitivity by injecting the error in a patched copy and measuring the error of the attitude, height, speed and wind estimates, or the reaction of the fault detection.
- The same for the actuators: servos below 2 g and of 9 g, motor with speed controller, battery.
- Timing: the delay from stick to surface and from sensor to surface in the simulator, against what the real boards and radio link will show.
- Faults: what real failures look like, against "silent or zero".

Leads:

- Inertial sensor: it sits at the centre of gravity, so there is no lever arm. Its biases are constant during a flight. White noise that grows linearly with throttle stands in for vibration, although real vibration is narrow-band at motor speed and can alias or clip. There are no scale, alignment or cross-axis errors. The accelerometer clips at 16 g and the gyro never does. Acceleration is the difference of successive velocities, which jump at release and at touchdown.
- GNSS: 10 Hz, 0.12 s late, a slow wander (1.2 m horizontally, 2.5 m vertically, over 60 s) plus white noise, and white velocity noise of 0.08 and 0.15 m/s. The receiver's own filtering, which lags in turns, is absent. So are dropouts, degradation with bank or antenna shading, accuracy estimates and the wait for a first fix.
- Barometer: hydrostatic at sea-level density, a wander of 8 Pa over 300 s and 1.5 Pa of white noise. There is no static-pressure error from airspeed, sideslip, throttle or the airflow through the pod, although the dynamic pressure at 6 m/s is 22 Pa, the pressure of 1.8 m of height.
- Airspeed: ½ρ·max(0, u)·|V| with 3% scale error, 0.3 Pa offset and 0.5 Pa of white noise. There is no lag in the tubing, no limit on flow angle and no temperature or density error. A blocked tube reads zero.
- Compass: a unit field with 67° dip and 2.5° declination, an offset of 0.02 of the field, a throttle-proportional 0.03 on two axes and 0.01 of white noise. There is no soft-iron error, and no field from the motor current that changes direction with the wiring.
- All sensors are sampled on one clock, without jitter, lost samples or computing time in the flight computer. `flight/README.md` says the real step time has not been measured.
- Servos are a first-order lag of 40 ms without rate limit, dead band, backlash, resolution or load. Thrust follows the throttle signal at once.
- Radio: frames at 50 Hz, perfect until switched off. There is no packet loss, no varying delay and no hold behaviour of the receiver. The supply stays at 5.0 V, so the supervisor's voltage monitoring is never exercised.
- Faults: a sensor works or is silent. Nothing is stuck, drifting, noisy or intermittent.

### Brief E: simulation engine and cockpit

You are a numerical analyst who builds real-time simulators. Your subject is `aircraft_step` and `advance` in `aircraft.c`, the order of work in `Flight::advance`, the use of random numbers, the main loop in `main.cpp`, `transmitter.cpp` and `CameraRig` in `scene.cpp`. The cockpit can only be read, not run, unless you are on Windows.

Deliver:

- A convergence study of the integrator: error against step size for both airframes in a glide, in a spiral dive and through a stall; the observed order; and the margin between the 1 ms step and the fastest mode. Include the effect of the kinks in `coefficients()` and of holding controls and wind constant over a step.
- The multi-rate schedule: the order of work inside one millisecond and the delays it implies between sensor sample, estimator, controller, supervisor, servo and airframe, compared with the real boards.
- The random processes: whether gusts and sensor noise keep their statistics when the step size changes.
- Reproducibility: whether one seed gives one flight on every compiler and platform.
- The cockpit: delay from stick to picture, behaviour when the frame rate drops, and what the cameras do to the pilot's cues.

Leads:

- `std::normal_distribution` is implementation-defined, so one seed gives different gusts and sensor noise under MSVC and under libstdc++, and the continuous integration runs both. Floating-point contraction and the maths libraries add to the difference.
- The real-time loop caps a frame at 0.05 s, so simulated time runs slow below 20 frames per second. The sticks are read once per frame.
- The pilot's view zooms in as the glider flies away: the field of view narrows from about 58° to about 6° at 80 m. A real 50 cm glider at 100 m spans 0.3°. Judge whether the view teaches the pilot to rely on attitude cues that reality withholds.
- There is no sound, although motor pitch is a real cue for speed and power.
- The quaternion is advanced by addition inside the Runge-Kutta stages and normalised once per step.
- Ground contact is tested once per millisecond at five points.

### Brief F: validation, calibration and uncertainty

You are a specialist in system identification and uncertainty quantification. Your subject is every parameter, the tests, the documents and the plan for stage 3.

Deliver:

- A provenance table for every parameter of both airframes and for the constants of `flight.cpp` and `sensors.cpp`: value; origin (measured, maker's figure, derived by formula, estimated, or tuned until a behaviour appeared); and a plausible range with the reason.
- Sensitivity: local derivatives and a Monte Carlo run over those ranges, a few hundred samples, for trim speed, sink, stall speed, mode time constants, the bank reached with 1° and 5° of fixed rudder, climb rate and endurance. Name the few parameters that carry most of the variance.
- Robustness of the software verification: fly the scenarios of `autopilot_test` over the same spread, with a patched copy of `flight.cpp`. Report the share that passes, and so whether today's pass is a property of the software or of one parameter set.
- A validation plan for stage 3. Manoeuvres: glides at several trims, doublets or 3-2-1-1 inputs on each axis, a phugoid release, rudder steps into a spiral, power steps, stalls. Signals, rates and accuracy, within the logging budget stated in `Design/small-glider.md`. Which parameters each manoeuvre identifies, and by which method. What the simulator needs for the comparison: parameter files, replay of logged surface commands, trajectory export for both airframes. And what can be measured now without flying: mass, centre of gravity, inertia by a swing test, control throws, static thrust and current against throttle, hand-glide tests.
- The stand-in problem. The final aircraft is the Ranger 600: 60 cm, 85 g, ailerons, a 65 mm pusher propeller. The simulator flies a dropped 50 cm rudder-elevator design in its place. Say which conclusions transfer, which do not, and what a Ranger model needs.

Leads:

- `aircraft_test` checks the model against `sizing.py`. That is consistency, not validation.
- Comments in the parameter sets show values tuned to behaviour: a tail area chosen so that 2° of elevator does not end in a dive, a tail incidence chosen for a trim speed.
- Nothing can load a parameter set, replay a logged flight or export a trajectory from `Flight` without recompiling. `glide` covers only the 50 cm glider with fixed controls.
- Every test flies one parameter set per airframe. The seeds vary only the noise.

## Phase 2: refutation

An agent that is handed a hypothesis tends to confirm it, and a confident wrong number is worse than none. Before anything enters the report, three verifiers attack the findings: one takes briefs A and B, one C and D, one E and F.

Send each verifier the same shared sections as the specialists, your decision list and model card, and, for every finding you would rank in the top half, only the claim: ID, title, where, now, reality, effect and the probe behind the number. Withhold the specialist's argument. Ask the verifier to try to break each claim:

- Does the cited code do what the finding says?
- Derive the effect independently, or measure it with a probe of its own. Does the number hold within a factor of 1.5?
- Is the "reality" side right? Check the source, and the Reynolds number and scale it applies to.
- Is the effect larger than the parameter spread?
- Would the proposed change do harm elsewhere: stiffness, parameters that cannot be identified, a test that then passes for the wrong reason?

The verdict for each finding is confirmed, confirmed with a corrected number, refuted, or not checkable here, each with its evidence.

Then you decide. Drop what was refuted. Where specialist and verifier disagree and a probe of your own cannot settle it, report the disagreement as open; do not pick a side. Merge findings that two specialists reached from different directions, and raise their confidence.

## Phase 3: the report

Write `Design/simulator-realism.md` and leave it uncommitted. Follow the plain style of the other documents in `Design/`: a date line, a bold opening sentence that carries the conclusion, short sentences, tables for comparisons, and equations where they carry the argument. Eight pages at most before the appendices.

1. **Verdict.** One paragraph: what the simulator can be trusted for today, and where it would mislead.
2. **Trust table.** Rows: flight model (longitudinal, lateral, stall and beyond, propulsion and energy), atmosphere, launch and landing, each sensor, actuators and timing, numerics, cockpit. Columns: the three uses. Each cell says adequate, adequate with a caveat, misleading or unknown, and names the finding behind it.
3. **What to change, in order.** Rank by effect on decisions and test verdicts, weighted by confidence, against effort. For each item: the change at equation level, where it goes in the code, the number it corrects, its new parameters and where their values come from, the test that guards it, and the effort. Mark the three to do first, and those that should wait for flight data.
4. **Defects.** What is wrong and not merely simplified, listed separately, because it needs no trade-off.
5. **Decisions at risk.** For each decision of the phase-0 list: does it hold over the parameter spread and the confirmed findings?
6. **Parameters.** The provenance and sensitivity table, and the short list that dominates the uncertainty.
7. **Validation plan.** Bench measurements now, manoeuvres and logging for stage 3, and what the simulator needs before it can be compared with a log.
8. **Leave alone** and **not worth modelling yet**, one line each.
9. **Open disagreements** between specialist and verifier.
10. **Appendices.** The model card, the probes with commands and output, and the references, with their "from memory" marks.

If an agent twice fails to deliver in the format, take its task over yourself. In your closing message give the verdict, the three changes to make first, and whatever could not be verified.
