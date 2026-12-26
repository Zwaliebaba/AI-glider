# Claims for verifier 3: engine, cockpit, validation and uncertainty (specialists E and F)

## Claim 1 (E1, F1, also B4, C2, C8): the hands-off throw is a knife edge

- Where: `simulator/src/flight.cpp` `launch()`, `step_throw()` (7.5 m/s through the air, 3° nose up, wings level); `simulator/tests/flight_test.cpp` `hands_off_throw_lands()` (calm, one flight); `sim/src/aircraft.c` `coefficients()`.
- Now: 50 cm glider, calm: lands at 18.1 m with 1.62 m/s of sink against a limit of 2.0. The throw is 1.27 times trim speed, so the glider zooms to 2.5 m, slows to 4.53 m/s (below its stall speed) and brushes the stall.
- Effect: 0.01° of bank at release → crashed by the simulator's own rule (sink 2.45 m/s, bank reaches 23°). In the simulator's own wind, thrown level: at 2 m/s 27 of 40 seeds crash (E); landed out of 50 at 1/2/3/4 m/s: 11/14/10/10 (C); 23 to 33% land at 0.3 to 4 m/s out of 30 seeds (F). Thrown at 5.5 to 6.5 m/s the 50 cm glider lands 100% up to 1 m/s of wind (F); thrown at 8.0 m/s it crashes in calm air. The EasyStar at 7.5 m/s: 100% up to 1 m/s, 90% at 2 m/s, 47% at 4 m/s. In a held stall from an exactly level start, round-off decides which wing drops: the sign of the bank at 4 s flips between step sizes of 2, 1, 0.5 and 0.25 ms.
- Probes: E `throw_flight`, `throw_tilt`, `run_stall_repro.sh`; F `probe_throw*`, `probe_touchdown`; C `hands_off_wind.cpp`, `launch_env.cpp`.

## Claim 2 (E3): one seed is not one flight across compilers

- Where: `simulator/src/sensors.h` `noise3()` (`vec3(noise(s), noise(s), noise(s))`), the two GNSS `vec3(noise…)` calls in `sensors.cpp`, `Flight::step_wind()`, `std::normal_distribution`.
- Effect: g++ and clang++ with the same standard library draw the three components in a different order (first gyro sample of seed 2: first and third value swapped). Whole flight, 50 cm, seed 1, wind 4 m/s, autopilot: positions differ by 4.3 m after 10 s and 83.5 m after 60 s. With libc++ the gusts differ from the first step. Floating-point contraction (8.5 cm after 60 s) and 1-ulp maths library differences (about 1 cm) are immaterial. MSVC was not run; the claim for Windows rests on the C++ standard and on the repository's commit 10f782d.
- Probes: E `sens_gcc`, `sens_clang`, `sens_libcxx`, `run_repro.sh`.

## Claim 3 (E6): the roll stick reaches the rudder only inside the PC program

- Where: `simulator/src/transmitter.cpp` `Transmitter::read()` (`channels[YAW] = clamp(channels[YAW] + channels[ROLL], …)`); `supervisor/src/supervisor.c` (no mix); `supervisor/README.md` (channel table).
- Claim: in the real chain (transmitter, receiver, supervisor) channel 1 goes to servo 1 and channel 4 to servo 3 unchanged. The 50 cm glider has no ailerons, so on the real aircraft its roll stick would move nothing unless the transmitter is programmed with a mix that no document asks for. On the EasyStar the real roll stick moves the ailerons alone; in the simulator it also moves the rudder: bank after 1 s of 0.35 roll stick is 26.2° with ailerons alone and 35.4° as simulated (+35%).
- Probes: E `mix`.

## Claim 4 (E5): the pilot's view magnifies the glider up to 5 times

- Where: `simulator/src/scene.cpp` `CameraRig::update()`: tan of half the vertical field of view = clamp(4 m / distance, 0.05, 0.55).
- Effect: between 7.3 m and 80 m the glider has constant size on screen; beyond 80 m the field of view is 5.7°. On an assumed 24 inch screen seen from 0.60 m, the glider's angular size at the eye divided by its real one is 1.19 at 19 m, 2.3 at 37 m, 4.06 at 65 m and 4.98 beyond 80 m. With the glider 20 m up, the horizon is outside the picture at every distance from 19 to 300 m. The panel shows airspeed to 0.1 m/s with a stall warning.
- Probes: E `camera`.

## Claim 5 (F3, also C6c): the tests accept airspeeds below the model's own stall speed, and the stall margin rests on one unmeasured number

- Where: `simulator/tests/autopilot_test.cpp` (`holds`: lowest speed band `0.85 − 0.06 × wind` of cruise; `broken_sensor`: 0.7); `sim/src/aircraft.c` (`max_lift` 0.95 and 1.0); `flight/src/control.c` (cruise 6.4 and 8.4 m/s).
- Effect: stall speed in the model is 5.10 m/s (50 cm) and 6.61 m/s (EasyStar), 0.80 and 0.79 of cruise; the test floors at 4 m/s of wind (0.61) and with a broken sensor (0.70) lie below it. Over the parameter spread, cruise over stall speed is 1.149 / 1.272 / 1.386 (50 cm; 5th / 50th / 95th percentile) and below 1.2 in 24% of airframes; C_Lmax carries 80% of that variance.
- Probes: F `analyze_ol.py`, `hard_rows.py`.

## Claim 6 (F4): over the plausible parameter spread the feedback scenarios hold

- Effect: every `autopilot_test` check passes for 90.7% of 150 drawn 50 cm airframes (flight lost in 3.3%) and 96.7% of 150 EasyStars (0% lost). Over 100 draws of the world and sensor constants: 51% and 60% pass every check, with no 50 cm flight lost; gust intensity is the constant that breaks bands. Height lost in the rescue: 2.3 / 2.7 / 3.4 m (50 cm) against a band of 15 m.
- Check: that the patched copies reproduce the stock test at nominal values, that the parameter ranges in `params.py` are defensible (pick five that look too narrow or too wide and say so), and reproduce a sample of the Monte Carlo.
- Probes: F `cl.cpp`, `run_cl.sh`, `analyze_cl.py`, `params.py`, `verify_cl.py`.

## Claim 7 (F2): fallback bank is a steep function of rudder angle

- Effect: steady state after 60 s of fixed rudder, 50 cm: 0.5° → 4.8° of bank; 1° → 9.7°; 2° → 21.0°; 3° → 37.0° (sink 1.59 m/s); 4° → 58.2° (sink 3.57 m/s); 5° → 68.8° (13.9 m/s, sink 6.04 m/s). EasyStar: 1° → 15.7°; 2° → 24.9°; 4° → 40.1° (sink 2.12 m/s). Over the spread the bank at 1° is 6.9 / 10.1 / 14.1° (50 cm) and 9.7 / 16.5 / 28.0° (EasyStar); the smallest whole angle that ends in a spiral dive is 3° or less in 22% of 50 cm airframes.
- Probes: F `probe_rudder`, `analyze_ol.py`.

## Claim 8 (F6, also B9): the 50 cm glider stands in for the Ranger 600 in speed only

- Where: `Design/small-glider.md` (Ranger 600 Stunt: 600 mm, ailerons, pusher); `sim/src/aircraft.c` `aircraft_50cm_config` (4° and 16° of dihedral, no ailerons).
- Effect: a Ranger-like airframe (span 0.60 m, chord 0.09 m, 85 g, same tail volumes, re-trimmed to 5.90 m/s) with 5° of dihedral: spiral root +0.004/s in the glide and +0.135/s in level cruise against −0.437 and −0.244 for the stand-in; 1° of rudder gives 21.8° of bank against 9.7°. With 3°: 28.2°. Stall speed, level power and endurance carry over within 4%. B, with the 50 cm planform and other dihedral: 4°/8° → spiral −0.118/s; 3°/3° → +0.095/s; 0°/0° → +0.246/s.
- Probes: F `ranger_modes.out`, `ol`; B `p22_ranger_like.py`.

## Claim 9 (F8): `aircraft_test` checks the model against `sizing.py`, which shares its assumptions

- Effect: shared between the two: C_Lmax 0.95, Oswald factor 0.85, profile drag scaling, profile drag "midway between the sizing script's cases", avionics power. The model's glide ratio (6.83) is below the script's pessimistic case because the model adds tail profile drag on top of the script's whole-aircraft parasite drag; without it the glide ratio is 7.76. Only 9% (50 cm) and 18% (EasyStar) of the drawn airframes pass every `aircraft_test` band.
- Probes: F `analyze_ol.py`.

## Claim 10 (E4): fault verdicts rest on one seed each

- Effect: `broken_sensor(50 cm, airspeed)`, "highest speed, share of cruise", seeds 1 to 100: mean 1.213, largest 1.393 against the limit 1.35; seeds 25 and 46 fail; the test's seed 11 gives 1.287. All other fault cases: 0 failures in 800 flights. `rescues`, 800 flights: height lost 1.76 to 3.64 m.
- Probes: E `make_seeds.sh`, `run_seeds.sh`, `summarise.py`.

## Claim 11, quick checks by reading (E7, F7)

- E7: `simulator/src/main.cpp` `run()` caps the frame time at 0.05 s, so below 20 frames per second the simulation runs in slow motion (at 10 frames per second at half speed) and nothing on screen says so.
- F7: nothing in `sim/src`, `simulator/src` or `flight/src` reads a file; parameters are compiled in; `Flight` exports no trajectory; so a flight log cannot be replayed or compared without new code.

Claims 1, 2, 3, 5 and 6 matter most.
