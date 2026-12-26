## Annex A: one table per sensor

"Modelled" is what `simulator/src/sensors.cpp` computes. "Real part" figures marked (m) are datasheet values recalled **from memory, unverified**: the vendor sites could not be opened in this session. Figures marked (s) come from a source that was opened and is kept in `sources/`. "Sensitive?" is the measured answer of the flight software to the term, with the probe that shows it.

### A1. Airspeed: Sensirion SDP31 (chosen)

| Error term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Scale | 3 % of pressure, one standard deviation, fixed per seed (1.5 % of speed) | Chip: 3 % of reading (m). Installed: the flow through the chip drops pressure in probe and tubes. PX4's compensation for this chip with its reference probe and 1.5 mm tubes adds 15.6 % to the speed at 25 Pa (s: `sources/px4_airspeed.cpp`, evaluated in `out_px4_sdp3x.txt`). Position of probe and static port: several per cent of speed, unknown until calibrated in flight | **Yes.** D-2 |
| Offset | 0.3 Pa, one standard deviation | 0.2 Pa zero-point accuracy, 0.1 Pa repeatability (m) | No: 0.3 Pa is 0.04 m/s at 6.4 m/s |
| Noise | 0.5 Pa white per 50 Hz sample | 1/60 Pa resolution (s: `sources/px4_sdp3x.hpp`, scale factor 60 per Pa); chip noise well below 0.5 Pa (m) | No. The gusts of the wind model are larger |
| Flow angle | pressure = ½ρ·max(0,u)·\|V\|, a cosine law | An open tube holds total pressure within about 1 % up to 10 to 15 degrees (m) | No: the cosine law loses 1.5 % at 10 degrees |
| Density, temperature | none (ρ = 1.225 in simulator and estimator) | Chip is calibrated at 966 hPa: reading × 96 600/p (s: same PX4 file). Indicated speed is what the wing feels | No: 2 to 5 % of pressure, inside the scale term |
| Lag of the tubes | none | Step response of the chip < 3 ms (m); tube and volume: under 1 ms (`out_calc.txt`, item 5) | No |
| Faults | reads zero (blocked) | Zero is right for this flow-through chip when either port is blocked. Also real: leak or loose tube on the static side into the pod (reads high), half-blocked (reads low), stale value from the bus (stuck) | **Yes.** D-1 |

### A2. Satellite navigation: u-blox MAX-M10S (chosen)

| Error term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Position | Wander 1.2, 1.2, 2.5 m (60 s) plus 0.2 m white | 1.5 m CEP in open sky with a good antenna (m). A small antenna without ground plane (the design's own worry) is worse by an unknown factor | No for the flight. All errors × 3: attitude error 2.18 deg against 2.24, and 3 of 15 flights exceed the test's 7 m position band by 0.02 to 0.04 m; × 6: 15 of 15 (`out_gnss2.txt`). That band measures the injected wander itself |
| Velocity | White 0.08, 0.08, 0.15 m/s | 0.05 m/s (50 %, at 30 m/s) (m); in reality correlated in time, not white | Weak, see above |
| Delay | 120 ms, and the estimator assumes 120 ms | ArduPilot uses 0.12 s for the group that contains the M10, with the comment "F9 lag not verified yet from flight log, but likely to be at least as good as M8" (s: `sources/ap_gps_ublox.cpp`, `get_lag`) | Moderate. D-7 |
| Receiver's own filter | none | Present in every receiver; its lag depends on the dynamic model chosen in the receiver's configuration | Moderate. D-7 |
| Rate | 10 Hz | 10 Hz needs a reduced set of constellations on this module (m); the default with all four is lower | Not measured |
| Dropouts, shading in a bank | none | Short losses and fewer satellites when the antenna tilts | No: 3 s silent in every 10 s is flown through (`out_gnss3.txt`) |
| Accuracy estimate, fix type | none; `GnssFix` has no field for them | The receiver reports both with every fix | Matters for a frozen fix only. D-1 |
| Time to first fix | none; position counts from the true start | 25 to 30 s cold (m) | Not a flight matter: the driver must wait for it |
| Faults | silent | Also: repeats its last fix, jumps by 10 to 30 m near buildings and trees, velocity glitches | A fix that repeats is not noticed in level flight. D-1 |

### A3. Barometer: not chosen; figures for Infineon DPS310 and Bosch BMP388

| Error term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Height law | Hydrostatic with ρ = 1.225, the same constant as in the estimator | Density changes by ±5 % with weather and season: 5 m at 100 m | No |
| Slow error | Wander 8 Pa (0.67 m), 300 s | Chip: 0.5 to 1.5 Pa/K (m) while the pod warms and cools. Weather: about 1 hPa per hour on an ordinary day, which is 8 m per hour and grows without bound, where the model's wander stays within about 1.5 m | Height follows the barometer almost completely (99.8 % by the estimator's own weights). 8 m per hour of flight; see "not worth modelling yet" |
| Noise | 1.5 Pa white (12 cm) | 0.2 to 1.2 Pa depending on part and oversampling (m) | No: + 6 Pa of white noise changes nothing (`out_baro2.txt`) |
| Static-pressure error with airspeed | none | A port inside an open pod reads the pod's pressure: some tenths of the dynamic pressure, with either sign, changing with sideslip | ± 0.2: no band missed, height error 1.3 to 1.9 m against 1.25. + 0.5: EasyStar misses the 2.5 m height-estimate band in 9 of 15 flights (`out_baro1.txt`) |
| Static-pressure error with throttle | none | The propeller behind the pod lowers the pressure ahead of it; disc loading at full static thrust is 95 Pa (0.75 N on a 100 mm disc) and 226 Pa on the Ranger's 65 mm; 2 to 10 Pa at 3 to 10 cm ahead of the disc in flight (`out_calc.txt`, item 14) | ± 10 Pa: no band missed. ± 30 Pa: attitude error 4.1 to 4.7 deg, EasyStar misses the attitude band in 2 of 15 (`out_baro2.txt`) |
| Light, moisture | none | Some parts react to sunlight on the port | A jump of 30 Pa moves the glider by 3 to 4 m; 100 Pa is rejected and flagged after 2 s (`out_baro3.txt`) |
| Faults | silent | Also: stuck (stale bus value), drift, jump | **Stuck: yes.** D-1 |

### A4. Inertial sensor: not chosen; figures for TDK ICM-42688-P (and Bosch BMI270)

| Error term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Gyro offset | Constant, 0.5 deg/s one standard deviation | ±0.5 deg/s initial; 0.005 deg/s per K (BMI270: 0.02) (m) | No at realistic sizes: 0.3 deg/s per minute costs no band; 1.2 deg/s per minute costs the circle's attitude band in 14 and 15 of 15 flights (`out_imu2.txt`). ArduPilot's simulator uses 0.05 deg/s per minute by default (s: `sources/ap_sitl.cpp`, `DRIFT_SPEED`) |
| Accelerometer offset | Constant, 0.15 m/s² | ±20 mg = 0.2 m/s²; 0.15 mg/K (m) | No: a drift of 0.12 m/s² per minute costs no band |
| Noise | White: 0.05 m/s² and 0.1 deg/s per 200 Hz sample | 70 µg/√Hz and 0.0028 deg/s/√Hz: 0.007 m/s² and 0.03 deg/s in 100 Hz (m). The model is 4 to 7 times above the chip | No |
| Vibration | White, + 0.5 m/s² and + 0.6 deg/s at full throttle | A tone at propeller speed (100 to 600 revolutions per second for these propellers) and its multiples. ArduPilot calls up to 30 m/s² normal and above 60 m/s² a problem (s: `sources/ap_vibe.rst`). The model is 60 times below that at full throttle | No for a tone with a 16 g range: 60 m/s² at full throttle changes the attitude error by 0.03 deg. **Yes with a 4 g range:** the same tone fails 15 of 15 flights. White noise of 30 m/s² per 1 kHz sample: 3 of 15 over the attitude band (`out_imu3.txt`) |
| Scale, alignment of axes | none | ±0.5 % scale, ±1 % cross-axis (m). The data rate of the chip's own clock is off by about 1 %, which the estimator's fixed 5 ms step turns into a scale error | No: 2 % costs no band |
| Mounting error | none | 1 to 3 degrees for a board in a foam pod, until a level calibration exists | No band missed. 2 degrees of roll become 2 degrees of true bank, a turn of 120 m radius at 6.4 m/s: see "not worth modelling yet" |
| Lever arm | none: the sensor is at the centre of gravity | 5 cm (small glider) to 15 cm (EasyStar) ahead | No: 5 and 15 cm, and three times that, cost no band (`out_imu1.txt`) |
| Range | Accelerometer clips at 16 g, gyro never | 16 g and 2000 deg/s (m). Largest true rate in the test's rescue: 132 deg/s and 1.7 g (`out_imu4.txt`) | No: a gyro limited to 250 deg/s gives the same rescue |
| Before the throw | The glider does not move at all | A hand sways by a degree or two per second | **Yes**, in the first half minute. D-9 |
| At the touchdown | Velocity set to zero within 1 ms; the reading clips at 16 g, so 0.16 m/s of the stop is felt | The stop lasts 0.05 to 0.3 s at a few g and is felt in full | **Yes**, after the flight. D-10 |
| Timing | One clock, 200 Hz, mean of five 1 kHz samples, no lost samples | Own clock, about 1 % off; samples can be lost | 2 % of samples lost: no band missed. 10 %: 8 and 10 of 15 flights miss the position band, heading error 15 to 18 deg (`out_imu2.txt`). The estimator counts samples and does not read a clock |
| Faults | silent | Also: repeats its last sample (caught by the estimator after 10 samples), offset jump after a knock | An offset jump of 2 deg/s on the roll gyro: attitude error 10 to 12 deg, nothing flagged. D-1 |

### A5. Compass: not chosen; figures for ST LIS3MDL and iSentek IST8310

| Error term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Offset (hard iron) | 0.02 of the field per axis, one standard deviation | That is a compass after a good calibration. Before it: chip offset up to twice the Earth's field (m), plus motor magnets and steel a few centimetres away | **Yes.** D-4 |
| Field of the motor current | 0.03 of the field at full throttle on x and z | A single wire with 3 A at 2 cm: 30 µT, 0.6 of the field (`out_calc.txt`, item 6). Twisted pairs reduce it by the ratio of spacing to distance. Direction depends on the wiring | 0.3 of the field across the heading at full throttle: heading error 17 deg, no band missed; 1.0: 90 deg, 1 of 15 flights (`out_compass2.txt`) |
| Soft iron | none | A few per cent | No: ±15 % gives a heading error of 12 to 13 deg and no missed band |
| Noise | 0.01 of the field, white | 0.3 to 0.4 µT, 0.007 of the field (m) | No |
| Dip, declination | 67 and 2.5 degrees, the same in the estimator | Right for the Netherlands | No |
| Faults | silent | Also: stuck, offset jump when something magnetic moves | Stuck: attitude error to 13.9 and 17.0 deg within 120 s, noticed in 6 and 7 of 20 flights, after 68 s at the earliest. D-1. Jump of 0.3 of the field: wind estimate off by 2 to 10 m/s, not noticed, no band missed in 60 s (`out_compass3.txt`) |

## Annex B: actuators

"Modelled" is `simulator/src/flight.cpp` (`step_servos`, `step_supervisor`) and `sim/src/aircraft.c` (`thrust`, `aircraft_power`). Real figures marked (m) are **from memory, unverified**.

### B1. Servos: about 1.5 g for the small glider (not chosen), 9 g class for the EasyStar (for example Tower Pro SG90, Hitec HS-55)

| Term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Lag | First order, 40 ms, the same for every surface and both gliders | 0.10 to 0.12 s for 60 degrees at the arm (m): a rate limit of 250 to 600 deg/s at the arm, with a short lag of its own loop | No: 10, 80 and 150 ms instead of 40 cost no band (`out_servo3.txt`) |
| Rate limit | none | as above; half of it at the surface with a 2:1 linkage | No: 300, 120 and 60 deg/s at the surface change nothing; the commands are small (`out_servo4.txt`) |
| Pure delay | none beyond the 5 to 10 ms of the frame timing | Pulse every 20 ms (known: `hardware.c`), then the servo's own dead time of 3 to 15 ms (m) | **Yes for the 50 cm glider.** D-6 |
| Dead band | none | 2 to 8 microseconds (m): 0.1 to 0.4 deg of surface at 20 microseconds per degree | ± 0.5 deg: pitch-rate spread 6.5 to 8.9 deg/s, lowest speed 0.838 to 0.803 of cruise on the 50 cm glider. D-3 |
| Play in gears and linkage | none | 0.5 to 2 deg at the surface for a small plastic-gear servo with a wire pushrod (m) | 1 deg: lowest speed 0.793; 2 deg: 0.741; 4 deg: 7 and 5 of 15 flights fail. D-3 |
| Centring, trim | Exact: 1500 microseconds is the trimmed neutral | ± 0.5 to 1 deg repeatability (m), plus whatever the pushrod length leaves; changes with temperature | **Yes.** D-3 |
| Force limit, blow-back | none | Stall torque 0.08 kg cm (1.5 g) to 1.5 kg cm (9 g) (m); far above the hinge moments at 6 to 13 m/s | Not measured; expected none at these speeds |
| Supply voltage | none | Speed and torque fall with voltage; a 1.5 g servo is made for one cell | Not modelled, nothing downstream reads it |

### B2. Motor and speed controller: not chosen (design: 65 mm propeller, one cell; EasyStar: 150 W on three cells)

| Term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Thrust against throttle | Proportional | Nearer to the square of the throttle for a controller that sets the motor voltage (m) | No for the autopilot: 0 of 15 flights (`out_drive1.txt`); the pilot feels it |
| Response | Instant | 0.1 to 0.2 s to spin a small propeller up (m) | No: 0.15 s costs no band, lowest speed 0.838 to 0.814; 0.5 s: 0.780 |
| Thrust against battery voltage | none | Falls with about the square of the voltage: to 0.65 from full to nearly empty on one cell (`out_calc.txt`, item 13) | **Yes for climb.** D-5 |
| Undriven propeller | No drag, no thrust below zero | A stopped or windmilling propeller has a drag area of 0.1 to 0.3 of its disc (m) | **Yes for the glide.** D-8 |
| Arming, start-up, low-voltage cut | Supervisor's arming only | The controller needs zero throttle to arm, may cut or reduce power at low voltage, and its 5 V output feeds servos and receiver | Not a flight-model matter; a bench test of the real controller |
| Vibration | White noise in the inertial sensor, proportional to throttle | A tone at propeller speed | No. See A4 |

### B3. Battery: 1100 mAh high-voltage lithium polymer cell (design); EasyStar three cells, 24.4 Wh in the simulator

| Term | Modelled | Real part and installation | Sensitive? |
| --- | --- | --- | --- |
| Energy | 3.7 Wh and 24.4 Wh, all of it usable; the motor stops when the count reaches zero | `sizing/sizing.py` counts 80 % (`USABLE_CHARGE`); a controller cuts earlier under load | **Yes for flight time:** 71 min against 57 min in level flight on the 50 cm glider (`out_drive2.txt`). D-5 |
| Voltage | none | 4.35 V full to about 3.5 V under load near empty for one cell (m), with sag under current from 0.05 to 0.1 ohm of internal resistance (m) | **Yes for climb.** D-5 |
| Temperature | none | Capacity and resistance worsen below 10 degrees C | Not measured |
| 5 V supply to the supervisor | Fixed 5.0 V | The controller's regulator; dips when servos stall. With one cell there is no 5 V without a step-up converter | The supervisor only blinks a light and sets a status bit below 4.5 V (`supervisor.c` lines 198 to 229). Nothing to simulate until something reads it |

## Annex C: timing

All simulator figures are measured (`out_timing.txt`); the real figures are a budget (`out_calc.txt`, item 4) from the repository's own constants (`supervisor/target/main.c`: 5 ms loop; `hardware.c`: 20 ms pulse period with the compare value loaded "only between pulses"; `crsf.h`: 420 000 baud) and, where marked (m), from memory, unverified.

| Path | Simulator | Real boards and radio | Difference |
| --- | --- | --- | --- |
| Stick moves, command to the servo changes | 10.5 ms mean (1 to 20): the radio frame every 20 ms, then the supervisor's 5 ms step | Transmitter and ExpressLRS at 250 Hz: about 6 ms (m); receiver frame 0.6 ms; supervisor 0 to 5 ms; pulse period 0 to 20 ms; pulse 1 to 2 ms: about 21 ms mean | Real is later by about 10 ms |
| Stick moves, picture changes | The above, plus the cockpit's frame (sticks are read once per picture, `main.cpp` line 411) and the monitor | Light | The simulator is slower than reality by one to two picture frames. Not material for a beginner |
| Sensor sample, command to the servo changes | 5 or 10 ms, mean 7.5: the frame of the flight computer every 10 ms, the supervisor every 5 ms, in step on one clock | Computing about 1 ms (m); frame every 10 ms; 0.62 ms on the wire; supervisor 0 to 5 ms; pulse period 0 to 20 ms; pulse 1 to 2 ms: 20.6 ms mean, 2 to 39 ms | Real is later by 13 ms in the mean and by up to 29 ms. D-6 |
| Command changes, surface has moved 63 % | 40 ms (the lag) | Dead time 3 to 15 ms (m), then a rate limit | Unknown until a servo is measured on the bench |
| Clocks | One clock for everything; no jitter, no lost sample, no computing time | Three clocks: sensor, flight computer, supervisor. The estimator advances 5 ms per sample whatever the sensor's clock does | 1 % of clock error acts as 1 % of gyro scale: no band missed at 2 % (`out_imu2.txt`) |
| GNSS fix | Exactly 120 ms late, and the estimator assumes 120 ms | 120 ms in ArduPilot for this family, by its own comment not verified from flight logs (s) | D-7 |
| Barometer, airspeed, compass | No delay | A few milliseconds of conversion time (m) | Not measured; small against the 20 ms period |

## Annex D: faults

What really fails, against what the simulator can show. Outcomes are from `out_faults1.txt` and `out_faults2.txt`: 20 flights per line and airframe, 120 s after the fault, 50 cm glider / EasyStar. "Noticed" means that the estimator stopped trusting a sensor. "Below stall" means true speed under 0.8 of cruise. Real failure kinds are from memory, unverified.

| Real failure | In the simulator | Noticed | Outcome |
| --- | --- | --- | --- |
| No fault | | | 3 / 0 flights miss a band (the bands were set for 2 m/s of wind) |
| Airspeed: a port blocked (water, dirt) | Yes: reads zero | 20 / 20, after 2.0 s | 5 / 2 miss a band; EasyStar banks to 51° once and is below stall in 5 |
| Airspeed: bus hangs, driver repeats its last value | No | 0 / 0 | Below stall in 13 / 12, bank beyond 45° in 6 / 7, on the ground in 3 / 6 |
| Airspeed: static side leaks into suction, or the tube is loose in the pod (reads high) | No | 0 / 0 | × 1.3: below stall in 10 / 8. × 1.5: below stall in 15 / 15, bank beyond 45° in 4 / 10 |
| Airspeed: half blocked or leaking on the pressure side (reads low) | No | 0 / 1 | × 0.5: all 20 fly too fast (band missed in 20 / 20), 1 / 0 on the ground |
| Barometer: no data | Yes: silent | 20 / 20, after 2.0 s | 3 / 1 miss a band; height then comes from GNSS |
| Barometer: repeats its last value | No | 0 / 0 | Height wanders by up to 112 m / 34 m; 2 / 3 on the ground |
| Barometer: jump from sunlight or a slammed hatch | No | 100 Pa: yes, after 2.0 s. 30 Pa: no | 30 Pa moves the glider by 3 to 4 m (`out_baro3.txt`, one flight) |
| GNSS: no fix | Yes: silent | 20 / 20, after 1.9 s | 3 / 1 miss a band |
| GNSS: repeats its last fix | No | 0 / 2 (after 19 s) | 6 / 5 miss a band; attitude error to 7.6° / 8.3°, bank to 22° / 19° |
| GNSS: jump of 10 to 30 m, velocity glitch | No | Position jumps are rejected sample by sample; 3 m/s of velocity error: after 2.1 s | No band missed (`out_gnss3.txt`, one flight) |
| Compass: no data | Yes: silent | 20 / 20, after 2.0 s | 3 / 0 miss a band |
| Compass: repeats its last value | No | 6 / 7, after 78 s / 68 s at the earliest | 11 / 8 miss the attitude band; error to 13.9° / 17.0° |
| Compass: offset jumps (something magnetic shifts) | No | 0.3 of the field: no. 1.0: after 2.0 s | Wind estimate off by 2 to 10 m/s (`out_compass3.txt`, one flight) |
| Inertial sensor: no data | Yes: silent | Supervisor, after 0.1 s | Fallback turn, as designed |
| Inertial sensor: repeats its last sample | No | Supervisor, after 0.1 s | The same: the software catches it (`out_imu4.txt`) |
| Inertial sensor: gyro offset jumps after a knock | No | 2°/s: 0 / 0. 5°/s: 20 / 20 after 5.2 s / 5.5 s | Attitude error to 12.6° / 10.7° and 25° / 24° |
| Radio: short fade | The T key, by hand | Supervisor, after 0.5 s | Fallback; motor locked until the throttle is lowered (`out_radio.txt`) |
| Radio: single frames lost | No | Not needed | No effect up to 60 % (`out_radio.txt`) |
| Supply: dip when the servos stall, receiver restarts | No (5.0 V fixed) | A light and a status bit below 4.5 V | Not simulated. A receiver restart is a radio loss of a second or two |
| Servo: stuck, stripped gear, pushrod off | No | Nothing can notice it | Not simulated, not measured here |
| Motor or controller: stops, cuts at low voltage | No (the motor stops only when the energy count is zero) | | Not measured here; the glide is the fallback case |
