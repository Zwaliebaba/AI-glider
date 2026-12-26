# Claims for verifier 2: world, sensors, actuators, timing (specialists C and D, with one claim shared with E)

Conventions used by the specialists: "50 cm" is the 81 g glider (trim 5.90 m/s, cruise 6.4 m/s), "EasyStar" the 760 g one (trim 8.16 m/s, cruise 8.4 m/s). W10 is the mean wind at 10 m. "Landed" and "crashed" are the simulator's own ground rule unless stated. The "15 flights" of specialist D are the flights of `holds` in `simulator/tests/autopilot_test.cpp` (wind 0, 2, 4 m/s, seeds 1 to 5), judged by that test's bands.

## Claim 1 (C1, also F2 and D-3): the 1° rudder fallback is proven only in still air

- Where: `simulator/tests/flight_test.cpp` `radio_loss_glides_down_in_a_turn()` (no wind, one seed); `simulator/src/flight.cpp` (`fallback_us = 1520`).
- Effect (C, unpatched library, 20 seeds): landed out of 20 at W10 = 0/1/2/3/4 m/s: 50 cm 20/20/20/17/10; EasyStar 20/17/13/11/9. The EasyStar crashes are dives: sink at touch up to 8.9 m/s, airspeed up to 17.6 m/s and bank up to 70° on the way. Also in calm air: right after the switch to fallback the EasyStar reaches 48° of bank, 14.6 m/s and 7.2 m/s of sink, and from a start at 18 m it hits the ground 9 s later at 6.1 m/s of sink; from 60 m and 100 m it lands.
- Effect (F, 60 seeds): survival 50 cm 100% / 100% / 60% at 0 / 2 / 4 m/s; EasyStar 100% / 67% / 33%.
- Probes: C `fallback_wind.cpp`, `descent.cpp`; F `probe_touchdown`.

## Claim 2 (D-3): the fallback and the autopilot's bank depend on servo centring and trim that the simulator assumes perfect

- Where: `simulator/src/flight.cpp` `step_servos` (a 40 ms lag and nothing else); `flight/src/control.c` (`ROLL_SUM_LIMIT = 0.3`).
- Effect: fallback after radio loss, soft landings out of 15 (wind 0, 2, 4 m/s, 5 seeds), 50 cm / EasyStar, by the rudder angle that really stands there: 0°: 13 / 5; 0.5°: 11 / 9; 1.0° (as commanded): 13 / 13; 1.5°: 15 / 8; 2.0°: 14 / 9; 2.5°: 12 / 0; 3.0°: 1 / 0. With the elevator standing 1° nose-up of trim: 10 / 3 of 15; 2° nose-up: 1 / 0. Autopilot with a surface standing off by a fixed angle: 3° of rudder fails 10 of 15 flights on the 50 cm glider; 2° of aileron fails 12 of 15 on the EasyStar, because the roll integrator is limited to 0.3 rad/s, which is worth 1.9° of rudder (50 cm) and 2.3° of aileron (EasyStar).
- Reality (from memory): small servos centre within 0.5 to 1° at the surface, with 0.5 to 2° of play.
- Probes: D `probe_fallback.cpp`, `probe_trim.cpp`, `probe_servo.cpp`.

## Claim 3 (C3): the air never rises

- Where: `simulator/src/flight.cpp` `wind()`, `step_wind()`: vertical gust 0.08 × W10 with zero mean, nothing in calm.
- Effect (a): height hold steers with throttle only and reaches zero throttle at about 0.8 m/s of rising air. In uniform lift of 1.0 / 1.5 / 2.0 m/s the 50 cm glider climbs to 8 / 46 / 85 m above its target within 60 s and the EasyStar to 16 / 54 / 93 m.
- Effect (b): the radio-loss circle inside a thermal of 1.5 m/s core and 40 m radius drifting with a 2 m/s wind: 2 of 3 50 cm flights are still airborne after 600 s.
- Reality: on a sunny light-wind day vertical gusts of 0.3 to 0.7 m/s between 2 and 100 m, thermal cores of 1 to 2.5 m/s (from memory and from spectra coded in TurbSim).
- Probes: C `holds_stats.cpp updraught=`, `descent.cpp thermal=`.

## Claim 4 (C4): "landed" accepts a wing-tip strike

- Where: `simulator/src/flight.cpp` `check_ground()`.
- Now: gentle means sink below 2 m/s, airspeed below 10 m/s, bank below 35°, pitch above −25°, the same for 81 g and 760 g.
- Effect: in the radio-loss circle flown by the autopilot (20° of bank, motor off) the EasyStar "lands" in 20 of 20 flights at W10 = 0, 2 and 4 m/s, and in all 60 a wing tip touches first, at 19° of bank and a ground speed of 8.1 to 8.6 m/s (median), up to 12.4 m/s. From the five contact points a tip touches first above 9.3° of bank (EasyStar) and 18.7° (50 cm). Judged by "no tip first and ground speed below 10 m/s", the EasyStar goes from 20 of 20 landed to 0 of 20. The rule also uses airspeed, not ground speed.
- Probes: C `descent.cpp`, `patched/flight_patched.cpp`, `summarise_descent.py`.

## Claim 5 (C5): wind always from the north with the nose into it hides an estimator failure

- Where: `simulator/src/flight.cpp` `wind()` (direction fixed), launch heading fixed; `simulator/src/sensors.cpp` (the tube reads zero in a tailwind); `flight/src/estimator.c` (`estimator_airspeed`: after 2 s of rejected readings the tube is marked failed for good).
- Effect: thrown downwind, the airspeed tube is written off within 3 s of the throw in 1 of 20 flights at 3 m/s, 1 to 2 of 20 at 4 m/s and 14 of 20 at 6 m/s. Carried for 5 s tail to wind, then turned and thrown into the wind: tube lost in 2 of 20 at 4 m/s and in 10 (50 cm) and 13 (EasyStar) of 20 at 6 m/s. In the two 50 cm flights at 4 m/s the glider then flies at up to 10.7 m/s while believing 8.5 m/s and sinks 18 to 22 m below its target height. The probe turns the wind by 180°, because the simulator cannot turn the glider in the hand.
- Probes: C `tailwind.cpp`, `holds_stats.cpp from=`.

## Claim 6 (C6 and C7): the gust model

- Where: `simulator/src/flight.cpp` `step_wind()`.
- Now: three independent first-order processes, time constant 2 s at any height and airspeed, standard deviations 0.20, 0.20, 0.08 × W10; one wind vector for the whole aircraft.
- Claim (a): against the low-altitude Dryden model of MIL-F-8785C (constants taken from JSBSim's `FGWinds.cpp`): horizontal intensity at 2/10/30/60 m is 0.18/0.17/0.16/0.14 × W10 and vertical 0.091 × W10; scale lengths 23/67/152/220 m horizontal and 3/10/30/60 m vertical. So the simulator's gusts are not weaker than the standard; at 30 m they are harder on the software: level flight at 30 m, W10 = 4 m/s, 20 seeds, 50 cm: speed scatter 0.52 against 0.34 m/s, lowest speed 0.79 against 0.90 of cruise, estimator speed error 1.39 against 0.50 m/s. `autopilot_test` passes with 0 failures under the MIL model.
- Claim (b): the missing gust difference across the span halves the roll disturbance of the EasyStar: bank scatter in level flight at W10 = 4 m/s 0.68° (simulator), 1.40° (MIL with roll gust). For the 50 cm glider the totals match by accident (2.04° against 2.13°).
- Claim (c): the test's lowest-speed band at 4 m/s of wind is 0.61 of cruise (`0.85 − 0.06 × wind` in `holds`), below the stall at about 0.79 of cruise, so a stalled glider would pass.
- Probes: C `wind_stats.cpp`, `reference_table.py`, `holds_stats.cpp`, `patched/ap_test_patched.cpp`, `sources/`.

## Claim 7 (D-1): a failed sensor is only ever silent or zero

- Where: `simulator/src/sensors.h` (`enum class Fault`), `Sensors::step`; `simulator/tests/autopilot_test.cpp` (`broken_sensor`).
- Effect (20 flights per fault and airframe, 120 s after the fault; 50 cm / EasyStar): airspeed stuck at its last reading: never noticed by the estimator, true speed below 0.8 of cruise in 13 / 12 flights, bank beyond 45° in 6 / 7, on the ground in 3 / 6. Airspeed pressure × 1.5: never noticed, below 0.8 of cruise in 15 / 15. Barometer stuck: never noticed, true height wanders by up to 112 m / 34 m. Roll-gyro offset jumps by 2°/s: never noticed, attitude error up to 12.6° / 10.7°.
- Probes: D `probe_faults.cpp`, `out_faults1.txt`, `out_faults2.txt`.

## Claim 8 (D-2): the airspeed scale error is modelled at 1.5% of speed

- Where: `simulator/src/sensors.cpp` (scale 1 ± 3% of pressure, offset 0.3 Pa); consumer `flight/src/estimator.c` `estimator_airspeed` (plain sqrt(2p/ρ)).
- Reality: the SDP3x passes a small flow that costs pressure in probe and tubes; PX4 corrects for it. Evaluated at 25 Pa, the plain formula reads 15.6% low in speed with PX4's reference probe and 1.5 mm tubes (from `sources/px4_airspeed.cpp`, `calc_IAS_corrected`, evaluated by `px4_sdp3x.py`).
- Effect: reading 10% of speed too high: 2 of 15 EasyStar flights fail; 15% too high: 9 of 15 (EasyStar) and 2 of 15 (50 cm); 20%: 15 of 15 and 8 of 15. Reading 15.6% too low: true speed 1.18 of cruise, level power +18% (50 cm) and +31% (EasyStar).
- Probes: D `probe_airspeed.cpp`, `probe_speedpower.cpp`, `px4_sdp3x.py`, `sources/`.

## Claim 9 (D-4): the compass is modelled as calibrated

- Where: `simulator/src/sensors.cpp` (offset 0.02 of the field per axis).
- Effect: an offset of 0.1 of the field on x and y: heading error 24°, wind estimate off by 3.4 to 4.6 m/s, no band missed. An offset of 0.3: 11 of 15 (50 cm) and 10 of 15 (EasyStar) flights fail, heading error 140 to 180°, wind estimate off by 21 to 23 m/s, and nothing is reported by the estimator.
- Probes: D `probe_compass.cpp`.

## Claim 10 (D-6 and E2, two independent specialists): the loop has none of the real boards' delays

- Where: `simulator/src/flight.cpp` `advance()`, `step_autopilot_link()`, `step_supervisor()`, `step_servos()`. Real chain: `supervisor/target/main.c` (5 ms loop), `supervisor/target/hardware.c` (20 ms servo pulse period, compare value changed only between pulses), `supervisor/include/supervisor/crsf.h` (baud rate).
- Now: from a sensor sample to a changed servo command 5 to 10 ms, then a 40 ms first-order lag. No pulse period, no dead time.
- Reality (from the repository's own constants): the pulse latch adds 0 to 20 ms, the pulse 1 to 2 ms, the supervisor loop 0 to 5 ms, the wire 0.6 ms: about 13 to 15 ms more than the simulator in the mean, up to 28 to 29 ms. Servo dead time, inertial chip filter and flight computer step time are unknown.
- Effect: 50 cm glider on the autopilot: pure extra delay of +50 ms makes the bands of `holds` fail at 4 m/s of wind, and +60 ms loses 4 of 5 flights (E) or 4 of 15 (D); the loop oscillates at about 2.2 Hz. With the known board timing alone bank RMS rises 17 to 19% and `holds` still passes; 20 ms more passes, 30 ms more fails one check, 40 ms more fails nine. EasyStar: nothing up to +160 ms. A longer first-order lag (80 or 150 ms in place of 40) costs no band.
- Probes: E `sched`, `delay`, `seeds_x`; D `probe_timing.cpp`, `probe_delay50.cpp`, `probe_servo.cpp`.

## Claim 11 (D-10): at touchdown the estimator does not feel the stop

- Where: `simulator/src/flight.cpp` `check_ground()` (velocity and rates set to zero in one step); `simulator/src/sensors.cpp` (acceleration from velocity differences, clipped at 16 g).
- Effect: the accelerometer reports only 0.16 m/s of the stop. One second after the landing the estimator still believes 5.3 to 6.4 m/s (50 cm) and 7.5 to 10.2 m/s (EasyStar) of ground speed, drops the airspeed sensor for good after 2 to 5 s, reports "sensor fault" at 5 s and "landed" only after 6.5 to 13.8 s.
- Probes: D `probe_touchdown.cpp`.

## Claim 12, quick check only (D-8 and A10): a stopped propeller has no drag

- Where: `sim/src/aircraft.c` `thrust()`.
- Effect: a drag area of 0.1 of the disc for the 100 mm propeller raises the 50 cm glider's sink by 14% (glide ratio 6.8 → 6.0); for the Ranger's 65 mm propeller by 6%. Specialist A, from blade area: +8 cm² gives +14% sink.
- Check the arithmetic and whether a drag area of 0.1 to 0.3 of the disc (D) or 0.6 to 1.0 of the blade area (A) is a plausible range for a stopped fixed propeller.

## Claim 13, quick check only (D-9): the hand that holds the glider does not move

- Effect: a sway of 2°/s with a 4 s period before the throw leaves a gyro bias error of 1.55°/s and an attitude error of up to 5.0° (50 cm) in the first 10 s after the throw.
- Probes: D `probe_hand.cpp`.

Claims 1 to 5, 7 and 10 matter most.
