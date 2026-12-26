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

Run from the repository root, with `/work/realism-review` a temporary directory outside the repository. Each agent keeps its sources in `/work/realism-review/<its letter>/` and only reads `/work/realism-review/build`.

```
# C probe against the flight model alone
gcc -std=c17 -O2 -Isim/include probe.c "/work/realism-review/build/sim/libglider_sim.a" -lm -o probe

# C++ probe against a whole simulated flight: wind, sensors, supervisor and autopilot
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include probe.cpp \
  "/work/realism-review/build/simulator/libglider_flight.a" "/work/realism-review/build/sim/libglider_sim.a" \
  "/work/realism-review/build/supervisor/libsupervisor_logic.a" "/work/realism-review/build/flight/libflight_software.a" -lm -o probe
```

- `aircraft_init()` accepts any `AircraftConfig`, so a probe against the flight model can perturb every airframe parameter freely.
- `derivative()` in `aircraft.c` is static, and the `Flight` class hard-codes its two airframes and its wind, launch, servo and sensor constants. To linearise the model, to perturb parameters with the autopilot in the loop, or to try another wind or sensor model, copy the source file into your own directory, patch the copy and compile it into the probe in place of the library object.
- `sim/tests/aircraft_test.c` and `simulator/tests/autopilot_test.cpp` show how to drive both levels. `/work/realism-review/build/sim/glide` prints a fixed-control trajectory of the 50 cm glider as CSV.
## Practical notes for this run

- The repository is at `/work/AI-glider`, at commit `b1a6712`. The code under review is identical to commit `ee79937`; the only later change is the prompt file `simulator/realism-review-prompt.md`, which you can ignore.
- `$WORK` is `/work/realism-review`. The build in `$WORK/build` exists and all four tests pass. Do not rebuild it and do not write into it. Your own directory is `$WORK/<your letter>/`.
- The machine has 4 cores and 15 GB, shared with five other agents working at the same time. Keep a single probe run under about three minutes and single-threaded. The whole simulated flight runs at roughly 400 times real time on one core.
- Network access is restricted to a short allowlist (GitHub, package registries, a few others). Most publishers and vendor sites will be refused. Try a source at most twice; if it cannot be opened, quote the number from memory and mark it "from memory, unverified". Do not let source hunting crowd out measurement.
- Python 3 with the standard library is available for analysis; numpy may be installable with pip. gcc and g++ are installed.
- Never write inside the repository.
- Write your complete return, all six parts, to `$WORK/<your letter>/report.md`. Then reply with parts 1 to 5 in full. Leave part 6, the probes and their output, in the file only, and keep the probe sources beside it so a verifier can rerun them.

## Decisions that rest on the simulator (lead's list)

| # | Decision or claim | Where it lives | What it depends on in the simulator |
| --- | --- | --- | --- |
| D1 | After radio loss without a working flight computer, the supervisor holds 1° of rudder with the motor off, and the glider circles down and lands softly. 5° would end in a spiral dive | `simulator/src/flight.cpp` (`fallback_us = 1520`), `sim/tests/aircraft_test.c` (`fixed_rudder_failsafe`), `simulator/tests/flight_test.cpp` | Spiral mode, dihedral effect, fin, yaw damping, trim speed |
| D2 | With a working flight computer, radio loss means a 20° circle with the motor off, down to a soft landing | `flight/src/autopilot.c`, `autopilot_test` (`radio_loss`) | Turn performance, stall margin in the turn, wind, landing classification |
| D3 | The horizontal tail of the 50 cm design: 0.0125 m², because with less, 2° of elevator led to a dive. Tail incidence 1.4° for a trim near 5.9 m/s | `sim/src/aircraft.c` | Static margin, downwash, tail lift slope, pitching moment |
| D4 | Controller settings: cruise speed 6.4 and 8.4 m/s, cruise throttle 0.33 and 0.16, throttle per m/s of climb, elevator and aileron per rate, rudder per roll, aileron limited to 0.4 of travel "or the tip stalls" | `flight/src/control.c` | Trim, drag polar, thrust curve, control power, roll and pitch dynamics, stall model, servo lag |
| D5 | Estimator settings: assumed sensor errors, the 0.12 s GNSS delay, rejection beyond 5 times the expected difference, a sensor fails after 2 s of disagreement, the no-sideslip assumption above 4 m/s | `flight/src/estimator.c` | Every sensor error model, sideslip in real turns and gusts, timing |
| D6 | The autopilot holds height, speed and bank in 0, 2 and 4 m/s of wind within the bands of `autopilot_test`, and adds 0.15 m/s of speed per m/s of estimated wind | `autopilot_test` (`holds`), `control.c` | Turbulence model, wind profile, gust response of the airframe |
| D7 | The autopilot may be switched on above 10 m; a rescue from 50° of bank costs at most 15 m | `flight/src/autopilot.c`, `autopilot_test` (`rescues`) | Spiral dive dynamics, pull-out, stall, elevator power |
| D8 | A hands-off throw lands softly 8 to 30 m away, for both airframes | `flight_test` (`hands_off_throw_lands`) | Launch model, trim, phugoid, ground contact rule |
| D9 | A single failed sensor (GNSS, airspeed, barometer or compass) is survivable; an inertial failure or two failures hand over to the supervisor | `autopilot_test` (`broken_sensor`, `two_broken_sensors`) | How real sensor failures look, against "silent or zero" |
| D10 | Climb and power: 2 to 4 m/s at full throttle on 7 to 10 W for the 50 cm glider; the EasyStar flies level at about 15% motor; flight time of 41 to 64 min for the final aircraft | `aircraft_test`, `simulator/README.md`, `Design/small-glider.md`, `sizing/sizing.py` | Thrust curve, propeller efficiency, drag, battery model |
| D11 | Speed is held with the nose and stays above 0.6 of cruise; stall about 5.1 m/s against 6.4 m/s cruise | `control.c`, `Design/small-glider.md` | C_Lmax, stall behaviour, airspeed sensor error at 22 to 30 Pa |
| D12 | Pilot guidance: full rudder ends in a spiral dive within seconds; 10% of trim takes the EasyStar from 8 to 13 m/s; fly only below about 3 m/s of wind | `simulator/README.md`, `Design/glider-design.md` | Lateral dynamics, trim curve, cockpit cues |
| D13 | The pilot learns hand launch and manual landing here, since neither is automated | `Design/glider-design.md`, `simulator/README.md` | Launch, ground effect, touchdown, view, delay from stick to picture |
| D14 | The 50 cm, 81 g rudder-elevator model stands in for the Ranger 600 (60 cm, 85 g, ailerons, 65 mm pusher propeller) "which has nearly the same speed" | `Design/small-glider.md`, `sim/include/sim/aircraft.h` | Whether conclusions transfer between the two |

## Model card (lead's reading of the code)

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

**Cockpit, `simulator/src/main.cpp`, `transmitter.cpp`, `scene.cpp`.** Each frame advances the flight by the measured frame time, capped at 0.05 s, and presents with vertical sync. The sticks are read once per frame through DirectInput, or from the keyboard, where a key moves the stick 35% of the way at 2.5 per second. On the 50 cm glider the roll stick is added to the rudder. The pilot's view stands at the launch point and narrows its field of view with distance (tan of half the vertical angle = clamp(4/distance, 0.05, 0.55)); the chase view follows 1.9 m behind. No sound.

**Software under test.** `flight/src/estimator.c` is a 17-state error-state Kalman filter (position, velocity, attitude, gyro bias, accelerometer bias, horizontal wind) at 200 Hz with scalar updates, a 5-sigma gate, and a no-sideslip pseudo-measurement above 4 m/s. `flight/src/control.c` holds speed with pitch, height and energy with throttle, and bank with rudder (and aileron on the EasyStar) through rate loops scaled with 1/V². `supervisor/` decides between pilot, autopilot and fallback.

## Return format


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
