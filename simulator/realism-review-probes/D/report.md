# Review D: sensors, actuators and links

Repository `/work/AI-glider` at commit `b1a6712`; nothing in it was changed. Every number below comes from a program kept in `/work/realism-review/D/`, where part 6 lists the command and the output file. The method: copies of `simulator/src/sensors.cpp` and `flight.cpp` with switchable error terms, linked into probes in place of the library objects. With every term off the copies compute what the library computes, byte for byte (2700 lines of state compared, `out_identity.txt`).

Conventions. "15 flights" are the flights of `autopilot_test` (`holds`): wind 0, 2 and 4 m/s, seeds 1 to 5, 60 s level and 60 s in a 20° circle, judged by that test's own bands. "20 flights" are the flight of `broken_sensor` with seeds 11 to 20 at 2 m/s and 11 to 15 at 0 and 4 m/s, watched for 120 s. Speeds are true airspeed as a share of the controller's cruise speed (6.4 m/s for the 50 cm glider, 8.4 m/s for the EasyStar); the 50 cm glider stalls near 0.80. Figures for real parts marked "(m)" are **from memory, unverified**: the vendor sites (u-blox, Sensirion) refused the connection, so no datasheet was opened. Figures marked "(s)" come from a source file that was opened and is kept in `sources/`.

## 1. Verdict

1. The models describe calibrated parts, perfectly installed, on one clock. Inside that assumption the flight software is robust: most leads (lever arm, scale, vibration tones to 60 m/s², GNSS outages, 60 % of radio frames lost, the 50° rescue) change no verdict.
2. Four decisions rest on what is left out. D9: a sensor that sticks or reads wrong instead of going silent is not noticed (airspeed stuck or 50 % high in pressure: 12 to 15 of 20 flights below stall speed). D11: the airspeed scale is 1.5 % where an installed tube can be 16 % off. D1: the 1° fallback turn is decided by 0.5 to 1.5° of servo centring and 1° of elevator trim. D10: full thrust and every joule until the battery is empty.
3. Fit for pilot practice as it is, except that the motor-off glide may be 6 to 40 % steeper in reality. Not yet fit to verify the software (needs fault kinds, installation and trim errors) nor for design numbers (battery, undriven propeller and airspeed scale each move power, climb or sink by up to 30 to 40 %).
4. With every term at a size that a calibrated build could plausibly have, the software still passes (1 of 15 flights fails on the 50 cm glider, none on the EasyStar): margins change, not verdicts, as long as someone calibrates and trims.
5. Almost every size given here for a real part is from memory, unverified. Stage-3 logs and a bench hour per servo, compass and battery replace them; each finding says how.

## 2. Findings

### D-1

- **ID:** D-1
- **Title:** A failed sensor is only ever silent or zero; one that keeps talking is not noticed
- **Class:** validation gap
- **Where:** `simulator/src/sensors.h` line 15 (`enum class Fault`); the `fault_` tests in `Sensors::step`, `simulator/src/sensors.cpp`; `simulator/tests/autopilot_test.cpp` (`broken_sensor`, `two_broken_sensors`).
- **Now:** Five faults. GNSS, barometer, compass and inertial sensor stop delivering; the airspeed sensor delivers 0 Pa. The estimator notices each within 2.0 s (the supervisor notices the inertial one within 0.1 s). Over 20 flights for each of the four faults that the autopilot flies through, none ends on the ground.
- **Reality:** A failing sensor usually keeps delivering: a driver repeats its last value when the bus hangs, a tube leaks or is half blocked, an offset jumps after a knock (m). ArduPilot's simulator keeps separate failure, offset and drift settings per sensor (s: `sources/ap_sitl.cpp`: `ACCEL1_FAIL`, `MAG1_FAIL`, `MAG1_OFS`, gyro `DRIFT_SPEED`). Zero is the right reading for a blocked port of this flow-through chip; it is one failure of several.
- **Effect:** 20 flights per fault and airframe, 120 s after the fault; 50 cm glider / EasyStar.
  - Airspeed stuck at its last reading: never noticed. True speed below 0.8 of cruise in 13 / 12 flights, bank beyond 45° in 6 / 7, on the ground in 3 / 6.
  - Airspeed pressure × 1.5 (the static side leaks into suction): never noticed. Below 0.8 of cruise in 15 / 15 flights, lowest 0.55 / 0.33, bank beyond 45° in 4 / 10.
  - Barometer stuck: never noticed. True height wanders by up to 112 m / 34 m, 2 / 3 flights on the ground. The height estimate follows the barometer to 99.8 % (`out_calc.txt`, item 9), so GNSS height cannot object.
  - GNSS repeats its last fix: not noticed in 20 / 18 flights; attitude error up to 7.6° / 8.3° (band 8°), bank up to 22° / 19°.
  - Compass stuck: noticed in 6 / 7 flights and then after 78 s / 68 s at the earliest; attitude error up to 13.9° / 17.0°.
  - Roll-gyro offset jumps by 2°/s: never noticed; attitude error up to 12.6° / 10.7° in all 20 flights. By 5°/s: noticed after 5.2 s / 5.5 s; error 25° / 24°.
  - For comparison, the simulator's own faults over the same 20 flights: 3 to 5 / 0 to 2 flights miss a band, against 3 / 0 with no fault. One of them is not harmless either: with the airspeed at zero the EasyStar banks to 50.7° in its worst flight and goes below 0.8 of cruise in 5 of 20. The test flies one seed.
- **Evidence:** `probe_faults.cpp` (`out_faults1.txt`, `out_faults2.txt`). Single flights of the test's own seed with more kinds and sizes: `out_airspeed2.txt`, `out_baro3.txt`, `out_gnss3.txt`, `out_imu4.txt`, `out_compass3.txt`.
- **Touches:** D9 directly. D5: the 5-times gate and the 2 s rule catch jumps (a 100 Pa barometer jump, a 3 m/s GNSS velocity error) but not a stuck or slowly wrong sensor. The stage-4 gate ("100 simulated flights, including sensor failures").
- **Change:** Give `set_fault` a kind: silent, stuck, scaled by a factor, offset jump, drift. About 40 lines in `sensors.cpp` and five keys in the cockpit. The patched copy beside this report has every one of them (`src/sensors.cpp`, fields `*_frozen`, `pitot_fault_scale`, `*_step`, `*_ramp` in `src/inject.h`). Sizes are choices, not constants: stuck needs none; pressure × 1.3 and × 1.5; gyro jump 2°/s. Source: guessed; replace with what stage 3 shows.
- **Test:** `broken_sensor` for each sensor and kind over the 20 flights above. Pass: the test's bands hold for 120 s, or the estimator reports the sensor within 5 s and the bands hold after that. Today this fails for airspeed stuck and × 1.5, barometer stuck, compass stuck and the gyro jump.
- **Effort:** S for simulator and test. The cross-checks in the flight software that the test then asks for are M and outside this review.
- **Confidence:** High that the software behaves so in this simulator (measured, 20 flights each). Medium that these are the kinds to expect, low on how often (from memory).

### D-2

- **ID:** D-2
- **Title:** The airspeed sensor is given 1.5 % of scale error; an installed tube can have ten times that, and the stall is 20 % below cruise
- **Class:** wrong magnitude
- **Where:** `simulator/src/sensors.cpp` lines 23, 24 and 76. Consumer: `flight/src/estimator.c` line 269, `sqrtf(2 * fmaxf(pressure, 0) / FLIGHT_AIR_DENSITY)`.
- **Now:** Reading = dynamic pressure × (1 ± 3 %) + 0.3 Pa + 0.5 Pa of noise, the first two drawn once per seed: 1.5 % of speed, one standard deviation. Nothing depends on throttle.
- **Reality:** Three terms, none modelled, and no calibration step exists in the repository.
  - The chip passes a small flow, which costs pressure in probe and tubes. PX4 corrects for it. Evaluated at 25 Pa (6.4 m/s), the plain formula that this flight software uses reads 15.6 % low in speed with PX4's reference probe and 1.5 mm tubes, and 2.4 % high if no probe loss applies (s: `sources/px4_airspeed.cpp`, function `calc_IAS_corrected`; evaluated by `px4_sdp3x.py`). The tube length does not matter (under 0.01 Pa).
  - Where probe and static port sit: several per cent of speed until calibrated in flight (m).
  - The propeller behind the pod lowers the pressure ahead of it: at full throttle 2 to 9 Pa at 10 to 3 cm ahead of the 100 mm disc (12 Pa at 3 cm for the Ranger's 65 mm), against 25 Pa of dynamic pressure at cruise (momentum theory on the axis with the simulator's thrust, `out_calc.txt` item 14). On the static side that reads as more speed with more throttle.
- **Effect:**
  - Reading 10 % of speed too high: EasyStar 2 of 15 flights fail (circle bank 33.6° off target). 50 cm glider: no band missed, lowest speed 0.755.
  - 15 % too high: 9 of 15 (EasyStar) and 2 of 15 (50 cm). 20 %: 15 of 15 and 8 of 15, lowest speed 0.587 and 0.685, bank to 78° on the EasyStar.
  - 10 % too low: 7 (50 cm) and 6 (EasyStar) of 15 flights leave the test's speed band on the fast side; mean true speed 1.17 and 1.16 of cruise.
  - 15.6 % too low: true speed 1.18 of cruise against 0.98 in still air; power in level flight + 18 % (50 cm, 3.11 to 3.68 W) and + 31 % (EasyStar, 13.5 to 17.8 W); flight time on the simulator's battery 71 to 60 min and 108 to 82 min.
  - 10 Pa more at full throttle: lowest speed in the autopilot's climb 0.900 to 0.825 (50 cm), in level flight 0.838 to 0.798; no band missed. 20 Pa: 0.751 in the climb and 2 of 15 flights fail. EasyStar: no effect (throttle 0.16).
- **Evidence:** `probe_airspeed.cpp` part 1 (`out_airspeed1.txt`), `probe_speedpower.cpp` (`out_speedpower.txt`), `probe_static.cpp` (`out_static1.txt`, `out_static2.txt`), `px4_sdp3x.py` (`out_px4_sdp3x.txt`).
- **Touches:** D11 (stall margin), D4 (cruise speed and throttle were set on a true speed), D6, D10 (power), D5 (assumed airspeed error 0.5 m/s).
- **Change:** Make the scale an installation value of the airframe, drawn per seed from the range not yet excluded (for now − 15 to + 10 % of speed), and add a term in Pa proportional to throttle (0 to 10 Pa). Six lines; both are in the patched copy (`pitot_scale`, `pitot_throttle`). Parameter source: fitted from stage-3 logs. Scale: airspeed against GNSS ground speed over full circles in light wind. Throttle term: throttle steps at constant attitude. Until then the range is a guess bounded by PX4's model.
- **Test:** `holds` with the scale at − 15, − 10, + 5 and + 10 % and with 10 Pa at full throttle. Pass: the existing bands, and true speed never below 0.85 of cruise. Today: fails at + 10 % (EasyStar, 2 of 15); the speed limit fails on the 50 cm glider at + 5 % (0.795).
- **Effort:** S
- **Confidence:** High on the sensitivity (measured). Medium on the size: PX4's correction belongs to its own probe, and this glider's probe is not designed. Low on the throttle term (theory, no pod).

### D-3

- **ID:** D-3
- **Title:** Every surface stands exactly where it is told; the 1° fallback turn and the autopilot's bank both depend on that
- **Class:** missing effect
- **Where:** `simulator/src/flight.cpp`, `step_servos` (a first-order lag of 40 ms and nothing else) and line 35 (`fallback_us = 1520`, 20 microseconds per degree). `flight/src/control.c` line 11 (`ROLL_SUM_LIMIT`).
- **Now:** Surface = command through a 40 ms lag. 1500 microseconds is exactly the trimmed neutral, on every servo, for ever. No dead band, no play.
- **Reality:** A small servo with a wire pushrod: dead band 2 to 8 microseconds (0.1 to 0.4°), play 0.5 to 2° at the surface, centring within 0.5 to 1°, and a neutral that is wherever the pushrod length left it (m). The pilot's transmitter trim is not in the pulse widths that the supervisor's fallback or the autopilot send.
- **Effect:**
  - Fallback after radio loss, soft landings out of 15, 50 cm / EasyStar, by the rudder that really stands there: 0°: 13 / 5. 0.5°: 11 / 9. 1.0° (as commanded): 13 / 13. 1.5°: 15 / 8. 2.0°: 14 / 9. 2.5°: 12 / 0. 3.0°: 1 / 0. In still air all 5 land up to 2.5° / 2.0°, and none at 3.0° / 2.5°.
  - Fallback with the elevator standing 1° nose-up of trim: 10 / 3 of 15. 2° nose-up: 1 / 0. 1° nose-down: 12 / 11. 2° nose-down: 13 / 0.
  - Autopilot, surface standing off by a fixed angle: rudder 2° on the 50 cm glider gives a mean bank of up to 3.1°; 3° fails 10 of 15 flights. Aileron 1° on the EasyStar is absorbed; 2° fails 12 of 15 with a mean bank of up to 15°. The cause: the roll integrator is limited to 0.3 rad/s, which at cruise speed is 1.9° of rudder on the 50 cm glider (gain 0.25) and 2.3° of aileron on the EasyStar (gain 0.30), and about a tenth less at the 1.05 of cruise that is flown. Elevator ± 2°: absorbed.
  - Not explained: in two mixed runs with 1° and 2° of play and no fixed offset, one EasyStar flight in 15 held a mean bank of 10.7° and 10.9° through the 60 s of level flight (`out_combined2.txt`, `out_servo6.txt`).
  - Autopilot, play of 1° / 2° in total: spread of pitch rate 6.5 to 9.3 / 11.8 °/s, lowest speed 0.838 to 0.793 / 0.741 (50 cm). Play of 4°: 7 of 15 (50 cm) and 5 of 15 (EasyStar) flights fail. Dead band ± 0.5°: 8.9 °/s and 0.803.
- **Evidence:** `probe_fallback.cpp` (`out_fallback2.txt`), `probe_trim.cpp` (`out_trim1.txt`, `out_trim2.txt`), `probe_servo.cpp` parts 4 to 6 (`out_servo4.txt` to `out_servo6.txt`).
- **Touches:** D1 (the 1° is inside the servo's centring error), D4 (the integrator limit and the gains were set with perfect trim), D11 (lowest speed), D8 (hands-off throw).
- **Change:** In `step_servos`: an offset per servo drawn per seed (0.5° standard deviation), a dead band (0.2°) and play (1°). Twelve lines, all in the patched copy (`servo_offset`, `servo_deadband`, `servo_backlash`). Parameter source: bench. Clamp the servo with its real linkage, step the pulse by 5 microseconds up and down, read the surface against a pointer: dead band, play and centring in ten minutes per servo. Until then: guessed.
- **Test:** `radio_loss_glides_down_in_a_turn` with the rudder from 0 to 2° and the elevator ± 1° off trim, wind 0, 2 and 4 m/s, 5 seeds. Pass: a soft landing in 14 of 15 at every value. Today: fails (EasyStar 9 of 15 at 0.5° and 8 of 15 at 1.5° of rudder, 3 of 15 with 1° of up elevator; 50 cm glider 11 of 15 at 0.5°).
- **Effort:** S
- **Confidence:** High on the sensitivity (measured). Medium on the servo figures (from memory). Note that the nominal case already loses 2 of 15, all at 2 and 4 m/s of wind; that part belongs to the wind and ground-contact reviews.

### D-4

- **ID:** D-4
- **Title:** The compass is modelled as calibrated; between 0.1 and 0.3 of the field in offset the estimator loses heading and wind
- **Class:** uncertain parameter
- **Where:** `simulator/src/sensors.cpp` line 22 (offset 0.02 of the field per axis) and line 81 (0.03 of the field at full throttle, along x and z).
- **Now:** Offset 0.02 of the field per axis (one standard deviation, fixed per seed), motor field 0.03 at full throttle in a fixed direction, noise 0.01. Heading error in the test's flights: 5°.
- **Reality:** 0.02 is a compass after a good calibration. Before one, the chip's own offset and the magnets of motor and servos a few centimetres away give 0.3 to 2 times the field (m). The repository has no calibration step and no check of one. Motor current: 0.01 to 0.6 of the field depending on distance and on whether the wires are twisted (`out_calc.txt`, item 6).
- **Effect:**
  - Offset 0.1 of the field on x and y: heading error 24°, wind estimate off by 3.4 m/s (50 cm) and 4.6 m/s (EasyStar) against 2.3 and 2.5; no band missed.
  - Offset 0.3: 11 of 15 (50 cm) and 10 of 15 (EasyStar) flights fail. Heading error 140 to 180°, wind estimate off by 21 to 23 m/s, attitude error 12 to 13°, mean speed 1.14 to 1.18 of cruise because the speed target follows the estimated wind.
  - Motor field 0.3 of the field across the heading at full throttle (ten times the model): heading error 17° (50 cm) and 9° (EasyStar), no band missed. 1.0: 90° and 35°, 1 of 15 and 0 of 15.
- **Evidence:** `probe_compass.cpp` parts 1 and 2 (`out_compass1.txt`, `out_compass2.txt`).
- **Touches:** D5 (assumed compass error 10°), D6 (0.15 m/s of speed per m/s of estimated wind), later the waypoint stage.
- **Change:** Make the offset an installation value with two settings, "as built" (0.5 of the field) and "calibrated" (0.03), and let the test demand that the software either calibrates or refuses to fly on the first. Two lines in the simulator. Parameter source: bench. Turn the finished glider through a full circle on a wooden table, motor off and at three throttle settings, and log the field.
- **Test:** `holds` with offsets of 0.05, 0.1 and 0.3. Pass: the existing bands and a wind estimate within 3 m/s at 0.05 and 0.1; at 0.3 the estimator must report the compass. Today: 0.3 fails 10 to 11 of 15 and nothing is reported.
- **Effort:** S
- **Confidence:** High on the sensitivity (measured). Medium on the sizes (from memory and a hand calculation).

### D-5

- **ID:** D-5
- **Title:** The battery is an energy count: full thrust and every joule until it is empty
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c` lines 158 to 161 (`thrust`) and `aircraft_power`; `Flight::battery_left` in `simulator/src/flight.cpp`; the supervisor is always given 5000 mV.
- **Now:** Thrust = static thrust × throttle × (1 − V/V0), whatever the state of charge. The motor runs until 3.7 Wh (50 cm) or 24.4 Wh (EasyStar) are used.
- **Reality:** One lithium cell falls from 4.35 V to about 3.5 V under load (m). At a fixed throttle the thrust follows about the square of the voltage: 0.65 near empty (`out_calc.txt`, item 13). `sizing/sizing.py` itself counts 80 % of the charge. ArduPilot's simulator has resting voltage, capacity and internal resistance (s: `sources/ap_sitl.cpp`, `BATT_VOLTAGE`, `BATT_CAP_AH`, `BATT_RES_OHM`).
- **Effect:** With thrust × 0.65: climb at full throttle 1.76 to 1.03 m/s (50 cm, − 41 %) and 3.69 to 2.52 m/s (EasyStar, − 32 %). At half throttle the 50 cm glider no longer reaches 40 m in 120 s. Level flight with the autopilot draws 3.11 W: 71 min on the simulator's count, 57 min on 80 % of it. The autopilot itself does not mind: 1 of 15 flights misses a band by 3.6°.
- **Evidence:** `probe_drive.cpp` parts 1 and 2 (`out_drive1.txt`, `out_drive2.txt`).
- **Touches:** D10 (climb and flight time), D4 (cruise throttle 0.33 is a throttle at full voltage), D13 (the last launch of a session climbs differently).
- **Change:** Voltage from state of charge and current (open-circuit curve and one resistance), thrust × (voltage / full voltage)², motor off below a cut-off. About 25 lines in `aircraft.c`. Parameter source: bench. One discharge of the chosen cell at 1 A and 3 A gives the curve and the resistance; a kitchen scale under the motor gives thrust against voltage. Until then: guessed.
- **Test:** `aircraft_test`: climb at full throttle at 100 %, 50 % and 10 % of charge. Pass: within 10 % of the bench curve once it exists. And a flight to empty must end at the cut-off, not at zero.
- **Effort:** M
- **Confidence:** High that the term is missing; medium on 0.65 (a square law, from memory, for a controller without speed regulation).

### D-6

- **ID:** D-6
- **Title:** The 50 cm glider's bank loop fails with 50 to 60 ms of extra pure delay; the real boards add 13 to 29 ms before the servo, and the model has only a lag
- **Class:** missing effect
- **Where:** `simulator/src/flight.cpp`: `step_autopilot_link`, `step_supervisor`, `step_servos`. Real chain: `supervisor/target/main.c` line 4 (5 ms loop), `supervisor/target/hardware.c` line 5 and lines 124 to 131 (20 ms pulse period, compare value "changed only between pulses").
- **Now:** From a sensor sample to a changed servo command: 5 or 10 ms (measured). Then one lag of 40 ms. No pulse period, no dead time.
- **Reality:** From the repository's own constants: computing about 1 ms, the frame every 10 ms, 0.62 ms on the wire, the supervisor's 5 ms loop, then up to 20 ms until the next pulse and 1 to 2 ms of pulse: 20.6 ms in the mean, 2 to 39 ms. That is 13 ms later than the simulator in the mean and up to 29 ms. The servo adds 3 to 15 ms of its own dead time (m).
- **Effect:** 50 cm glider, spread of roll rate in level flight at 2 / 4 m/s of wind: 14.8 / 28.9 °/s as modelled; with + 20 ms: 18.8 / 35.0 (+ 27 % / + 21 %); + 40 ms: 27.5 / 43.0; + 50 ms: 3 of 5 flights fail at 4 m/s; + 60 ms: 4 of 15, bank to 53°. The loop oscillates at 2.1 to 2.4 Hz, where 10 ms is 7.6° of phase. A longer lag does not do this: 10, 80 and 150 ms in place of 40 cost no band. In still air nothing shows at any delay. EasyStar: no band missed up to + 160 ms. A likely real chain with a good servo (20 ms pulses, 6 ms dead time, 10 ms lag) is neutral for roll (29.7 against 28.9 °/s), because its lag is shorter than the modelled 40 ms; with a poor servo (15 ms dead time, 20 ms lag, 150°/s, 2° of play) 3 of 15 flights fail on the 50 cm glider (speed up to 1.51 of cruise, lowest 0.681) and 6 of 15 on the EasyStar (bank bands).
- **Evidence:** `probe_timing.cpp` (`out_timing.txt`), `probe_delay50.cpp` (`out_delay50_1.txt`), `probe_servo.cpp` parts 1 to 3 and 6 (`out_servo1.txt` to `out_servo3.txt`, `out_servo6.txt`), `probe_rollmode.cpp` (`out_rollmode.txt`), budget in `calc_notes.py` item 4.
- **Touches:** D4 (`rudder_per_roll` 0.25 for the 50 cm glider), D6 (bands at 4 m/s of wind), D14 (the Ranger has ailerons and other servos).
- **Change:** Hold the supervisor's output until the next 20 ms pulse, with a phase drawn per seed; give the servo a dead time and a shorter lag. Fifteen lines, in the patched copy (`pwm_period_ms`, `pwm_phase_ms`, `servo_dead_ms`, `servo_tau`). Parameter source: the 20 ms is known from `hardware.c`. Dead time and lag of the servo: bench, a step filmed at 240 pictures per second or read from the servo's potentiometer. Until then: guessed 5 ms and 10 ms.
- **Test:** `holds` for the 50 cm glider with the chain on and 20 ms added. Pass: the existing bands, and a roll-rate spread at 4 m/s of at most 1.3 times that without the 20 ms. Today, with 20 ms added to the modelled chain: 1.21; with 40 ms: 1.49.
- **Effort:** S
- **Confidence:** High on the margin and on the budget's 20 ms pulse term (measured; read from the code). Medium on the rest of the budget; low on servo dead time (from memory).

### D-7

- **ID:** D-7
- **Title:** The GNSS delay in the simulator and the delay the estimator assumes are the same constant, and the receiver's own filter is missing
- **Class:** uncertain parameter
- **Where:** `simulator/src/sensors.cpp`, GNSS block (a fix 120 ms old, every 100 ms); `flight/src/estimator.c` line 14 (`GNSS_DELAY_MS = 120`).
- **Now:** Position and velocity are the truth of exactly 120 ms ago plus wander and white noise. The estimator steps back exactly 120 ms. The test cannot see an error in that number.
- **Reality:** ArduPilot uses 0.12 s for the group of receivers that contains the M10, with the comment "F9 lag not verified yet from flight log, but likely to be at least as good as M8"; for the two series before it the 0.12 s is "based on flight logs" (s: `sources/ap_gps_ublox.cpp`, `get_lag`). Every receiver also filters its velocity; how much depends on its settings (m).
- **Effect:** Fix 100 ms later than assumed (220 ms): largest attitude error in level flight 2.24 to 3.50° (50 cm) and 1.45 to 2.52° (EasyStar); lowest speed 0.838 to 0.785. 200 ms later: 4.31° and 3.39°. 400 ms later: 6.46°, 1 of 15 flights over the band. Velocity smoothed by the receiver with 0.2 s: 3.74° and 2.92°; 0.5 s: 4.60° and 3.36°; 1.0 s: 6.07°, 1 of 15. No flight leaves the height, speed or bank bands.
- **Evidence:** `probe_gnss.cpp` parts 1 and 2 (`out_gnss1.txt`, `out_gnss2.txt`).
- **Touches:** D5 (the 0.12 s), D6 through the attitude estimate in turns.
- **Change:** Draw the delay per seed from 120 ± 60 ms and pass the velocity through a first-order filter of 0.2 s. Five lines, in the patched copy (`gnss_delay_ms`, `gnss_filter_tau`). Parameter source: fitted from stage-3 logs, by shifting the logged GNSS velocity against the integrated accelerometer until they agree best; one flight with turns is enough.
- **Test:** `holds` at 60, 120 and 220 ms and with the 0.2 s filter. Pass: attitude band as now. Today: passes; the largest attitude error rises from 2.24° to 3.50° against bands of 4° to 6°.
- **Effort:** S
- **Confidence:** High on the sensitivity (measured). Medium on the realistic spread (one opened source, which itself says "not verified").

### D-8

- **ID:** D-8
- **Title:** An undriven propeller has no drag
- **Class:** missing effect
- **Where:** `sim/src/aircraft.c` lines 158 to 161: thrust is zero at zero throttle and never negative.
- **Now:** Motor off means the propeller is not there. Sink in the glide: 0.855 m/s (50 cm, glide ratio 6.8), 0.829 m/s (EasyStar, 9.8).
- **Reality:** A stopped or windmilling fixed propeller has a drag area of roughly 0.1 to 0.3 of its disc (m; folding propellers avoid it). For the simulator's 100 mm propeller that is 0.9 to 2.7 times the drag area of the whole 50 cm body (0.00088 m²).
- **Effect:** 50 cm glider with its 100 mm propeller: sink + 14 %, + 28 %, + 42 % for 0.1, 0.2, 0.3; glide ratio 6.8 to 6.0, 5.3, 4.8. With the Ranger's 65 mm propeller: + 6 %, + 12 %, + 18 %. EasyStar, 178 mm: + 13 %, + 26 %, + 39 %; glide ratio 9.8 to 8.6, 7.7, 7.0. Trim speed does not move.
- **Evidence:** `probe_prop.c` (`out_prop.txt`), on the flight model alone.
- **Touches:** D1 and D2 (both glide down with the motor off), D10, D14 (the stage-9 criterion "measured glide ratio at least 7").
- **Change:** A drag area that applies while the throttle is zero: three lines in `aircraft.c` (`prop_drag_area` in the patched `flight.cpp` shows the place). Parameter source: fitted from stage-3 logs, as the difference between the logged sink with the motor off and the model. Until then: guessed, which is why the range is wide. This overlaps the propulsion review; one of the two should carry it.
- **Test:** `aircraft_test`: glide ratio with the motor off against the logged value, within 10 %.
- **Effort:** S
- **Confidence:** High that the term is missing. Low on its size.

### D-9

- **ID:** D-9
- **Title:** The hand that holds the glider before the throw does not move at all
- **Class:** missing effect
- **Where:** `simulator/src/flight.cpp`, phase `Ready`: position and attitude are fixed. Consumer: the alignment in `flight/src/estimator.c` (400 samples, "still" below 6°/s).
- **Now:** Perfectly still for as long as the glider is held. Gyro offset error at the throw 0.01°/s; attitude error in the first 40 s of flight at most 1.2° (50 cm) and 1.6° (EasyStar).
- **Reality:** An arm holding 80 g to 700 g sways by a degree or two per second (guessed; turning the glider by 3° during the 2 s of alignment is 1.5°/s). The estimator takes that sway for gyro offset.
- **Effect:** Sway of 2°/s with a 4 s period, thrown after 3 s: gyro offset wrong by 1.55°/s at the throw; attitude error up to 5.0° (50 cm) and 5.5° (EasyStar) in the first 10 s after the throw, still 3.0° and 3.7° between 10 and 20 s and 2.0° between 20 and 40 s. Sway of 4°/s: 9.1° and 9.4°. A 9 Hz tremor of 2°/s: nothing. In the test's flights, where the autopilot takes over after a climb to 30 m, nothing changes (0 of 15, 2.33° against 2.24°).
- **Evidence:** `probe_hand.cpp` parts 1 and 2 (`out_hand1.txt`, `out_hand2.txt`).
- **Touches:** D5 (alignment), D7 (how soon after the throw the autopilot may be used), stage 3 ("our state estimate matches the logged flight": the first half minute will not).
- **Change:** A slow sway in the `Ready` phase: 25 lines, in the patched copy (`step_hand`, `hand_sway_rate`). Parameter source: fitted from stage-3 logs. The logger records the gyro before every throw; ten throws give amplitude and period.
- **Test:** A throw after 3 s of 2°/s sway. Pass: attitude error below 3° in the first 40 s of flight. Today: 5.0° and 5.5°.
- **Effort:** S
- **Confidence:** High on the mechanism (measured). Low on the size of a real sway (guessed).

### D-10

- **ID:** D-10
- **Title:** At touchdown the simulator stops the glider within one millisecond, and the estimator does not feel it
- **Class:** defect
- **Where:** `simulator/src/flight.cpp` line 181 (`check_ground` sets velocity and rates to zero); `simulator/src/sensors.cpp` lines 32 to 36 (acceleration from velocity differences, limited to 16 g).
- **Now:** The velocity goes from 5.8 to 10.3 m/s to zero in one 1 ms step. The acceleration of that step is limited to 16 g for 1 ms, so the accelerometer reports 0.16 m/s of the stop.
- **Reality:** A belly landing on grass takes 0.1 to 0.5 s at a few g (m). The sensor feels all of it. The simulator's README says that the glider stops where it first touches the ground; it does not say what that does to the estimate.
- **Effect:** After the landing the estimator still believes 5.3 to 6.4 m/s (50 cm) and 7.5 to 10.2 m/s (EasyStar) over the ground one second later, drops the airspeed sensor after 2 to 5 s for good, drops GNSS and reports status "sensor fault" at 5 s, and reports "landed" after 6.5 to 7.9 s (50 cm) and 9.6 to 13.8 s (EasyStar).
- **Evidence:** `probe_touchdown.cpp` (`out_touchdown.txt`), three seeds per airframe.
- **Touches:** D2 (the end of the radio-loss circle), D13 (what the status shows after a landing), any later logic that acts on "landed" or on a sensor fault near the ground.
- **Change:** Let the ground decelerate the glider over a sliding distance (friction of about 0.5 g) instead of setting the velocity to zero: ten lines. Parameter source: fitted from stage-3 logs of real landings (the logger sees the stop).
- **Test:** After the landing of `radio_loss`: believed ground speed below 1 m/s within 1 s of standstill, and no sensor reported. Today: 6.5 to 13.8 s and two sensors reported.
- **Effort:** S
- **Confidence:** High (measured; the cause is visible in the two lines named).

## 3. Sound

- **Reproducible.** The sensor model draws from its own seeded generator, and with nothing injected the patched copies match the library byte for byte.
- **The throw.** The hand accelerates the glider evenly over 300 ms and the sensors feel it (`flight.cpp` lines 71 to 76). No jump at release.
- **Rates and averaging.** 200 Hz inertial data as the mean of five 1 kHz samples, 10 Hz GNSS, 50 Hz for the rest: these are what such parts deliver.
- **GNSS error sizes.** Wander of 1.2 m and 2.5 m with a 60 s memory and 0.08 m/s of velocity noise are in line with a 1.5 m receiver (m). The flight does not depend on them: three times as much changes no flown quantity.
- **Outages and jumps.** GNSS silent for 3 s in every 10 s, position jumps of 10 and 30 m for 10 s, a barometer jump of 100 Pa: flown through with no band missed; the 5-times gate rejects the jumps.
- **Blocked tube reads zero.** Right for this flow-through chip (m); D-1 is about the other failures.
- **A stale inertial sample** is caught within 0.1 s and handed to the supervisor, like a silent one.
- **Rescue from 50° of bank.** Unchanged under every error tried: + 40 ms of delay, 2° of play, a rate limit of 150°/s, a tube 10 % high, a gyro limited to 250°/s, 2 % scale with 2° of mounting error, a swaying hand. Height lost 1.5 to 2.5 m (50 cm) and 0.5 to 0.9 m (EasyStar) against the 15 m of D7.
- **The 40 ms lag itself.** 10, 80 or 150 ms in its place cost no band, so its exact value does not matter. What matters is in D-6.
- **Radio.** 30 % and 60 % of frames lost at random cause no mode change. A fade of 0.4 s does nothing; one of 0.6 s sends the supervisor to its fallback, as switching the radio off does, and the motor then stays locked until the throttle is lowered. The cockpit's T key already offers that.
- **Dip and declination.** 67° and 2.5° east, right for the Netherlands and the same on both sides.
- **All terms together at calibrated sizes** (tube 5 % high, static error 0.2 of dynamic pressure and 10 Pa with throttle, GNSS 50 ms late with double noise, sensor 2° off level with 1 % scale and a 20 m/s² tone, compass 0.1 of the field, a good servo chain, a swaying hand): 1 of 15 flights fails on the 50 cm glider (one bank excursion in the circle, at a lowest speed of 0.764), none on the EasyStar. Leaving out one group of terms at a time gives 0 to 2 of 15 and 0 to 1 of 15. Heading error grows from 5° to 30°, wind error from 2.3 to 4.7 m/s (50 cm) and 2.5 to 6.3 m/s (EasyStar).

## 4. Not worth modelling yet

- Lever arm of the inertial sensor, 5 cm and 15 cm, and three times that: 0 of 15 flights, attitude error changes by at most 0.4°.
- Gyro and accelerometer scale, ± 2 %: 0 of 15.
- Sensor clock 1 % off: the same as 1 % of gyro scale, since the estimator counts samples.
- Vibration as a tone, up to 60 m/s² and 23°/s at full throttle, also placed at 203 and 397 Hz to alias: 0 of 15, attitude error + 0.03°. (With the sensor set to a 4 g range the same tone fails 15 of 15: a setting to check, not a model to build. White noise of 30 m/s² per 1 kHz sample, 60 times the model, puts 3 of 15 over the attitude band: the level to expect is a stage-3 number.)
- Gyro offset drift of 0.3°/s per minute: 0 of 15; attitude error in the circle 0.9 to 1.8° (50 cm) and 1.0 to 2.1° (EasyStar). ArduPilot's simulator uses 0.05 by default (s). (1.2°/s per minute fails 14 and 15 of 15.)
- Accelerometer offset drift of 0.12 m/s² per minute: 0 of 15.
- 2 % of inertial samples lost: 0 of 15. (10 %: 8 to 10 of 15 miss the position band.)
- Gyro range: the largest true rate in the test's rescue is 132°/s; a 250°/s limit changes nothing.
- Mounting error of the sensor board, 2° of roll: no band missed, but a steady turn of 120 m radius at 6.4 m/s. A level calibration, not a model.
- GNSS noise and wander × 3: no flown quantity changes; 3 of 15 flights exceed the test's 7 m position band by 0.02 to 0.04 m, a band that measures the injected wander itself.
- GNSS outages, shading in the bank, first-fix time, accuracy estimates: outages of 3 s in 10 s cost nothing.
- Barometer noise + 6 Pa: nothing.
- Barometer static-pressure error of ± 0.2 of the dynamic pressure: height error 1.3 to 1.9 m against 1.0 and 1.25 m, 0 of 15. (+ 0.5: the EasyStar misses the 2.5 m height-estimate band in 9 of 15.)
- Barometer suction with throttle, ± 10 Pa at full throttle: 0 of 15. (± 30 Pa: attitude error 4.1 to 4.7°, EasyStar 2 of 15.)
- Weather and warming of the barometer: 8 m per hour and 0.8 m per 10 K. Matters when flights last an hour and the 10 m rule is used late in them.
- Lag of the airspeed tubes: under 1 ms. Flow angle: the model's cosine law loses 1.5 % at 10°. Density: inside the scale term of D-2.
- Compass soft iron ± 15 %: heading error 12 to 13°, 0 of 15. Motor field up to 0.3 of the field: 0 of 15.
- Servo rate limit of 300, 120 and 60°/s at the surface: no change; the commands are small.
- Thrust that lags by 0.15 s: lowest speed 0.838 to 0.814, 0 of 15. Thrust that follows the square of the throttle: 0 of 15 for the autopilot.
- Random radio frame loss up to 60 %: no mode change in 55 s. 25 lost frames in a row are needed (once in 7.8 days at 50 %).
- Supply voltage of the supervisor: nothing reads it but a light and a status bit.
- Delay from stick to picture: the simulator is one to two picture frames slower than reality.

## 5. Leads

Inertial sensor
- No lever arm: **confirmed** absent, **refuted** as material (`out_imu1.txt`: 0 of 15).
- Constant biases: **confirmed**; not material at a realistic 0.05 to 0.3°/s per minute (`out_imu2.txt`). A drift of 1.2°/s per minute would fail 14 to 15 of 15.
- White vibration proportional to throttle: **confirmed**, at 0.5 m/s² for full throttle, 60 times below the 30 m/s² that ArduPilot's documentation still calls acceptable (s: `sources/ap_vibe.rst`); **refuted** as material for tones while the range is 16 g; broadband noise of 30 m/s² per 1 kHz sample costs the attitude band in 3 of 15 flights (`out_imu3.txt`).
- No scale, alignment or cross-axis error: **confirmed** absent; scale not material, alignment turns the glider (`out_imu1.txt`, `out_imu2.txt`, `out_calc.txt` item 11).
- Accelerometer clips at 16 g and the gyro never: **confirmed**; not material in flight (`out_imu4.txt`: 132°/s, 1.7 g). The 16 g limit is what hides the touchdown (D-10).
- Acceleration from velocity differences jumps at release and touchdown: release **refuted** (a 300 ms ramp); touchdown **confirmed** (D-10).

Satellite navigation
- 10 Hz, 0.12 s late: **confirmed**, and the estimator assumes the same number (D-7).
- Wander of 1.2 and 2.5 m over 60 s, white velocity noise: **confirmed**; not material (`out_gnss2.txt`).
- No receiver filter: **confirmed**; moderate (D-7).
- No dropouts, no shading: **confirmed** absent, **refuted** as material (`out_gnss3.txt`).
- No accuracy estimates: **confirmed**; `GnssFix` has no field for them. They would matter for a fix that repeats (D-1).
- No wait for a first fix: **confirmed**; a matter for the driver, not the flight.

Barometer
- No static-pressure error from airspeed, sideslip, throttle or pod flow: **confirmed** absent; **refuted** as material for the barometer at ± 0.2 of dynamic pressure and ± 10 Pa (`out_baro1.txt`, `out_baro2.txt`). **Corrected:** the same pressure field matters at the static side of the airspeed sensor (D-2).

Airspeed
- No tubing lag: **refuted** as an omission that matters (under 1 ms, `out_calc.txt` item 5).
- No flow-angle limit: **confirmed**; not material.
- No temperature or density error: **confirmed**; 2 to 5 % of pressure, inside D-2.
- A blocked tube reads zero: **confirmed** and right for this chip; **corrected** in that it is the only failure offered (D-1).

Compass
- No soft iron: **confirmed** absent, **refuted** as material (`out_compass1.txt`).
- No motor-current field with arbitrary direction: **corrected**. There is one, 0.03 of the field along x and z. Ten times that across the heading costs no band (`out_compass2.txt`). The term that matters is the fixed offset (D-4).

Timing
- One clock, no jitter, no lost samples, no computing time: **confirmed**. Lost samples and clock error not material at realistic sizes (`out_imu2.txt`); the missing delay is D-6.

Actuators
- Servos are a 40 ms lag only: **confirmed** (D-3, D-6).
- Thrust is instant: **confirmed**; not material (`out_drive1.txt`).

Links and supply
- Radio perfect at 50 Hz: **confirmed**; not material (`out_radio.txt`).
- Supply fixed at 5.0 V: **confirmed**; nothing downstream reads it. The battery behind it is D-5.

Faults
- Only "works" or "silent": **confirmed**, and it is the most material finding (D-1).

Beyond the leads: trim and centring of the servos (D-3), the hand before the throw (D-9), the undriven propeller (D-8), the throttle term in the airspeed reading (D-2), and that the test's single seed hides a 2-in-20 failure of the EasyStar with the simulator's own airspeed fault (D-1).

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

## 6. Probes

Everything is in `/work/realism-review/D/`. Nothing was written into the repository or into the shared build folder; the probes link against the libraries there (`sim/libglider_sim.a`, `supervisor/libsupervisor_logic.a`, `flight/libflight_software.a`, and for the identity check `simulator/libglider_flight.a`).

- `orig/`: untouched copies of `simulator/src/flight.cpp`, `flight.h`, `sensors.cpp`, `sensors.h`.
- `src/`: the patched copies and `inject.h`, the list of switchable terms. Every addition is marked "review D"; `diff -u orig/sensors.cpp src/sensors.cpp` and `diff -u orig/flight.cpp src/flight.cpp` show them. A second random generator serves the added terms, so the original random sequence is untouched.
- `harness.h`: the flights and bands of `autopilot_test` (`holds`, `broken_sensor`, `rescues`), with more measured. With nothing injected it gives the numbers of `autopilot_test -v` (checked below).
- `build.sh`, `build2.sh`, `build3.sh`: compile the patched copies with the library's flags (`g++ -std=c++20 -O3 -DNDEBUG`) and link one probe. The three differ only in which state of the patched copies they hold (2 added the hand and the propeller, 3 the throttle term of the airspeed reading); each state was checked to be identical to the library with nothing injected. Any probe can be rebuilt with `build3.sh`.
- `run_chain1.sh` to `run_chain7.sh`: ran the probes one after the other on one core.
- `sources/`: files fetched from GitHub and only read: PX4-Autopilot `src/lib/airspeed/airspeed.cpp`, `src/drivers/differential_pressure/sdp3x/SDP3X.hpp`, parameter files of `ekf2`; ArduPilot `libraries/AP_GPS/AP_GPS_UBLOX.cpp`, `libraries/SITL/SITL.cpp`, `libraries/AP_Airspeed/`; ardupilot_wiki `common-measuring-vibration.rst`.
- Not opened: any datasheet. `content.u-blox.com` and `sensirion.com` answered 403 through the proxy, once each.

Reading the sweep lines: `fail` = flights that miss at least one band of the test, out of those flown; `tiltL`, `tiltC` = largest attitude error in level flight and in the circle, degrees; `yawL`, `yawC` = largest heading error; `hErr`, `vErr` = largest error of estimated height (m) and airspeed (m/s); `windL`, `windC` = largest error of the wind estimate (m/s); `vLow`, `vMean` = true airspeed in level flight as a share of cruise; `hLow`, `hHigh` = true height against the target (m); `bankL` = largest bank in level flight; `qSD`, `elevSD` = spread of pitch rate (deg/s) and elevator (deg); then each missed band as name=value[low,high].

### Identity of the patched copies

Source: `probe_identity.cpp, build_identity.sh`. Builds the same program against the simulator's library and against the patched copies, flies six flights with a circle, a GNSS fault and a radio loss, prints the state every 0.2 s with 17 digits, and compares.

```
./build_identity.sh > out_identity.txt
```

`out_identity.txt`

```
IDENTICAL
2700 /work/realism-review/D/identity_lib.txt
5f2d0b8ed2dd1b6ecf6c2d1b144da36b  /work/realism-review/D/identity_lib.txt
5f2d0b8ed2dd1b6ecf6c2d1b144da36b  /work/realism-review/D/identity_patched3.txt
```

### The harness against the repository's test

Source: `probe_harness_check.cpp`. The first flight of `autopilot_test -v` (50 cm glider, no wind, seed 1) and the same flight through `harness.h`: the five estimate errors agree to the last printed digit.

```
/work/realism-review/build/simulator/autopilot_test -v | sed -n 1,26p > out_autopilot_test_v.txt; ./build3.sh probe_harness_check && ./probe_harness_check > out_harness_check.txt
```

`out_autopilot_test_v.txt`

```
50 cm glider
refuses
  ok   aligns first                                      1.000  [1, 1]
  ok   not in the hand                                   1.000  [1, 1]
  ok   pilot keeps control                               1.000  [1, 1]
50 cm, wind 0 m/s, seed 1
  ok   autopilot flies                                   1.000  [1, 1]
  ok   still flying                                      1.000  [1, 1]
  ok   level: lowest height, m                           0.317  [-2.5, 2.5]
  ok   level: highest height, m                          0.612  [-2.5, 2.5]
  ok   level: lowest speed, share of cruise              0.966  [0.85, 1.1]
  ok   level: highest speed, share of cruise             0.985  [0.9, 1.15]
  ok   level: bank to the left, deg                     -0.278  [-5, 5]
  ok   level: bank to the right, deg                    -0.016  [-5, 5]
  ok   estimate: attitude error, deg                     0.344  [0, 4]
  ok   estimate: speed error, m/s                        0.238  [0, 0.9]
  ok   estimate: height error, m                         0.655  [0, 2.5]
  ok   estimate: position error, m                       1.900  [0, 7]
  ok   circles                                           1.000  [1, 1]
  ok   circle: least bank, deg                           0.393  [-5, 5]
  ok   circle: most bank, deg                            0.903  [-5, 5]
  ok   circle: lowest height, m                          0.418  [-3, 3]
  ok   circle: highest height, m                         1.244  [-3, 3]
  ok   circle: attitude error, deg                       0.329  [0, 4]
  ok   stick back climbs                                 1.000  [1, 1]
  ok   pilot takes over                                  1.000  [1, 1]
```

`out_harness_check.txt`

```
50cm     wind 0 seed 1: attitude error 0.344 deg, airspeed error 0.238 m/s, height error 0.655 m, position error 1.900 m, circle attitude error 0.329 deg, bands missed 0
50cm     wind 2 seed 1: attitude error 0.800 deg, airspeed error 0.643 m/s, height error 0.653 m, position error 1.906 m, circle attitude error 0.456 deg, bands missed 0
50cm     wind 4 seed 1: attitude error 1.567 deg, airspeed error 1.150 m/s, height error 0.677 m, position error 1.905 m, circle attitude error 0.745 deg, bands missed 0
EasyStar wind 0 seed 1: attitude error 0.260 deg, airspeed error 0.236 m/s, height error 0.693 m, position error 1.901 m, circle attitude error 0.257 deg, bands missed 0
EasyStar wind 2 seed 1: attitude error 0.669 deg, airspeed error 0.691 m/s, height error 0.692 m, position error 1.901 m, circle attitude error 0.476 deg, bands missed 0
EasyStar wind 4 seed 1: attitude error 1.187 deg, airspeed error 1.183 m/s, height error 0.685 m, position error 1.903 m, circle attitude error 0.793 deg, bands missed 0
```

### Baseline

Source: `probe_baseline.cpp`. The test's 15 flights per airframe with nothing injected. Columns as explained in `harness.h` (`line`).

```
./build.sh probe_baseline && ./probe_baseline > out_baseline.txt
```

`out_baseline.txt`

```
50 cm, wind 0, seed 1 (compare with autopilot_test -v): attitude 0.344 speed 0.238 height 0.655 position 1.900 circle attitude 0.329 level h 0.317..0.612 circle h 0.418..1.244
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
baseline wind 0, seeds 1-5         50cm      0/ 5 |   1.18   0.35 |    4.2    1.4 |  1.25  0.24 |  0.49  0.32 | 0.966 1.009 |  -0.66   1.24   1.15 |   0.30   0.06 | 0: 
baseline wind 2, seeds 1-5         50cm      0/ 5 |   1.11   0.54 |    5.0    2.0 |  1.25  0.69 |  1.28  1.06 | 0.919 1.062 |  -1.06   1.45   4.63 |   3.23   0.23 | 0: 
baseline wind 4, seeds 1-5         50cm      0/ 5 |   2.24   0.88 |    5.0    2.4 |  1.14  1.30 |  2.28  1.94 | 0.838 1.120 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
baseline all winds, seeds 1-5      50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
baseline all winds, seeds 6-25*    50cm      0/60 |   2.38   1.22 |    9.6    2.9 |  1.24  1.43 |  2.31  2.12 | 0.793 1.050 |  -2.49   2.18   9.59 |   6.97   0.53 | 0: 
baseline wind 0, seeds 1-5         EasyStar  0/ 5 |   1.21   0.43 |    3.1    1.9 |  0.99  0.27 |  0.48  0.48 | 0.972 1.011 |  -0.66   0.98   1.17 |   0.20   0.04 | 0: 
baseline wind 2, seeds 1-5         EasyStar  0/ 5 |   0.85   0.58 |    3.6    2.4 |  1.00  0.72 |  1.34  1.51 | 0.922 1.047 |  -1.00   1.69   1.62 |   1.75   0.27 | 0: 
baseline wind 4, seeds 1-5         EasyStar  0/ 5 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.093 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
baseline all winds, seeds 1-5      EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
baseline all winds, seeds 6-25*    EasyStar  0/60 |   1.87   1.40 |    8.4    4.4 |  1.26  1.48 |  2.58  2.20 | 0.813 1.037 |  -2.24   2.59   3.63 |   3.53   0.54 | 0: 
```

### Airspeed: scale and faults

Source: `probe_airspeed.cpp`. Part 1: the tube reads a share of speed too high or too low. Part 2: faults on the test's own flight (seed 11, 2 m/s).

```
./build.sh probe_airspeed && ./probe_airspeed 1 > out_airspeed1.txt && ./probe_airspeed 2 > out_airspeed2.txt
```

`out_airspeed1.txt`

```
PART 1: speed read too high or too low by the given share (pressure by its square). 15 flights per line: wind 0, 2, 4; seeds 1-5
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
tube reads +0 % of speed           50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
      true airspeed, share of cruise: level mean 1.064 lowest 0.838 | circle mean 1.103 lowest 0.846 | throttle level 0.34 circle 0.39
tube reads -10 % of speed          50cm      7/15 |   1.93   0.95 |    5.2    2.5 |  1.24  2.17 |  2.38  2.49 | 0.946 1.174 |  -1.99   2.24   8.91 |   5.88   0.39 | 12: level-v-low=1.14[0.85,1.1] level-v-high=1.16[0.9,1.15] level-v-low=1.14[0.85,1.1] level-v-high=1.17[0.9,1.15] est-speed=0.91[0,0.9] level-v-low=1.12[0.85,1.1] level-v-high=1.17[0.9,1.15] level-v-low=1.12[0.85,1.1] level-v-high=1.15[0.9,1.15] level-v-high=1.48[0.9,1.47] level-v-high=1.53[0.9,1.47] level-v-high=1.48[0.9,1.47] 
      true airspeed, share of cruise: level mean 1.174 lowest 0.946 | circle mean 1.218 lowest 0.914 | throttle level 0.41 circle 0.48
tube reads -5 % of speed           50cm      0/15 |   2.09   0.86 |    5.1    2.4 |  1.25  1.70 |  2.15  2.00 | 0.887 1.116 |  -2.19   2.07   9.49 |   6.20   0.41 | 0: 
      true airspeed, share of cruise: level mean 1.116 lowest 0.887 | circle mean 1.157 lowest 0.862 | throttle level 0.37 circle 0.42
tube reads +5 % of speed           50cm      0/15 |   2.43   0.87 |    5.0    2.6 |  1.27  1.44 |  2.43  2.18 | 0.795 1.019 |  -1.92   2.26   9.30 |   6.80   0.45 | 0: 
      true airspeed, share of cruise: level mean 1.019 lowest 0.795 | circle mean 1.057 lowest 0.833 | throttle level 0.31 circle 0.36
tube reads +10 % of speed          50cm      0/15 |   2.58   0.80 |    5.2    2.7 |  1.27  1.71 |  2.60  2.52 | 0.755 0.978 |  -1.90   2.41   8.84 |   7.12   0.46 | 0: 
      true airspeed, share of cruise: level mean 0.978 lowest 0.755 | circle mean 1.017 lowest 0.728 | throttle level 0.30 circle 0.34
tube reads +15 % of speed          50cm      2/15 |   2.78   0.82 |    5.3    2.8 |  1.27  2.07 |  2.76  2.50 | 0.721 0.941 |  -1.86   2.27  13.40 |   7.96   0.49 | 4: level-v-high=0.87[0.9,1.15] est-speed=1.07[0,0.9] level-bank-right=13.40[-5,13] circle-bank-most=33.74[-5,15] 
      true airspeed, share of cruise: level mean 0.941 lowest 0.721 | circle mean 0.981 lowest 0.670 | throttle level 0.28 circle 0.33
tube reads +20 % of speed          50cm      8/15 |   3.03   1.00 |    5.4    3.4 |  1.28  2.27 |  2.92  2.93 | 0.685 0.907 |  -1.83   2.66  21.79 |   9.69   0.56 | 20: level-v-low=0.82[0.85,1.1] level-v-high=0.84[0.9,1.15] est-speed=1.31[0,0.9] level-v-high=0.88[0.9,1.15] est-speed=1.09[0,0.9] level-v-high=0.88[0.9,1.15] est-speed=1.03[0,0.9] level-v-low=0.85[0.85,1.1] level-v-high=0.88[0.9,1.15] est-speed=1.08[0,0.9] level-v-low=0.84[0.85,1.1] level-v-high=0.87[0.9,1.15] est-speed=1.13[0,0.9]
      true airspeed, share of cruise: level mean 0.907 lowest 0.685 | circle mean 0.948 lowest 0.664 | throttle level 0.27 circle 0.31
tube reads +0 % of speed           EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
      true airspeed, share of cruise: level mean 1.050 lowest 0.863 | circle mean 1.092 lowest 0.887 | throttle level 0.16 circle 0.18
tube reads -10 % of speed          EasyStar  6/15 |   1.24   1.27 |    5.6    3.0 |  0.98  2.37 |  2.62  2.77 | 0.957 1.160 |  -1.90   1.90   2.69 |   3.02   0.42 | 13: level-v-low=1.14[0.85,1.1] level-v-high=1.16[0.9,1.15] est-speed=1.12[0,0.9] level-v-low=1.15[0.85,1.1] level-v-high=1.17[0.9,1.15] est-speed=1.20[0,0.9] level-v-low=1.13[0.85,1.1] level-v-high=1.16[0.9,1.15] est-speed=1.10[0,0.9] level-v-low=1.13[0.85,1.1] est-speed=1.04[0,0.9] est-speed=1.69[0,1.6] est-speed=1.62[0,1.6] 
      true airspeed, share of cruise: level mean 1.160 lowest 0.957 | circle mean 1.211 lowest 1.013 | throttle level 0.19 circle 0.21
tube reads -5 % of speed           EasyStar  0/15 |   1.34   1.11 |    5.5    3.0 |  0.98  1.77 |  2.45  2.35 | 0.908 1.102 |  -1.75   2.36   2.90 |   3.23   0.46 | 0: 
      true airspeed, share of cruise: level mean 1.102 lowest 0.908 | circle mean 1.147 lowest 0.946 | throttle level 0.17 circle 0.19
tube reads +5 % of speed           EasyStar  0/15 |   1.57   0.82 |    5.4    2.6 |  1.02  1.58 |  2.61  2.15 | 0.823 1.006 |  -1.69   2.20   3.15 |   3.67   0.55 | 0: 
      true airspeed, share of cruise: level mean 1.006 lowest 0.823 | circle mean 1.046 lowest 0.815 | throttle level 0.15 circle 0.17
tube reads +10 % of speed          EasyStar  2/15 |   1.36   0.94 |    5.5    2.6 |  1.11  1.94 |  2.77  2.95 | 0.786 0.966 |  -2.48   2.19   3.31 |   3.90   0.60 | 2: est-speed=1.00[0,0.9] circle-bank-most=33.55[-5,15] 
      true airspeed, share of cruise: level mean 0.966 lowest 0.786 | circle mean 1.005 lowest 0.762 | throttle level 0.15 circle 0.17
tube reads +15 % of speed          EasyStar  9/15 |   1.41   1.35 |    5.6    3.1 |  1.13  2.31 |  3.05  3.06 | 0.729 0.928 |  -4.93   2.73  42.81 |   8.30   1.47 | 13: level-v-high=0.88[0.9,1.15] est-speed=1.34[0,0.9] est-speed=1.05[0,0.9] est-speed=1.00[0,0.9] est-speed=1.06[0,0.9] est-speed=1.13[0,0.9] est-speed=1.80[0,1.6] circle-bank-most=43.23[-5,10] est-speed=1.65[0,1.6] level-bank-left=-42.81[-13,5] est-speed=2.31[0,2.3] circle-bank-most=41.87[-5,15] circle-bank-most=16.76[-5,15] 
      true airspeed, share of cruise: level mean 0.928 lowest 0.729 | circle mean 0.971 lowest 0.655 | throttle level 0.14 circle 0.16
tube reads +20 % of speed          EasyStar 15/15 |   2.31   1.78 |    4.3    2.9 |  1.45  3.10 |  3.53  4.44 | 0.587 0.973 |  -6.75   5.49  78.26 |  33.57   6.38 | 66: level-h-low=-4.57[-2.5,2.5] level-h-high=3.06[-2.5,2.5] level-v-low=0.65[0.85,1.1] level-v-high=1.66[0.9,1.15] level-bank-left=-68.42[-5,5] level-bank-right=-14.86[-5,5] est-speed=2.53[0,0.9] circle-bank-least=-88.46[-5,5] circle-bank-most=-34.83[-5,5] circle-h-low=-4.54[-3,3] circle-h-high=3.27[-3,3] level-v-high=0.88[0.9,1.15]
      true airspeed, share of cruise: level mean 0.973 lowest 0.587 | circle mean 1.026 lowest 0.583 | throttle level 0.20 circle 0.22
```

`out_airspeed2.txt`

```

PART 2: faults 20 s after the autopilot took over, watched for 60 s. Seed 11, wind 2 m/s, as the test's broken_sensor.
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
none                                     50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.4  0.96 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: reads zero            50cm     | autopilot fly   |  0.97  1.29  1.04 |   -1.5    0.4 |   0.5   3.0  1.94 |   1.0  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
pressure times 0.70 (speed x 0.84)       50cm     | autopilot fly   |  1.02  1.32  1.03 |   -1.6    0.4 |   0.5   3.9  1.78 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
pressure times 0.50 (speed x 0.71)       50cm     | autopilot fly   |  1.04  1.54  1.01 |   -1.7    0.6 |   0.6   3.7  3.24 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: v-high=1.54[0.9,1.35] 
pressure times 0.25 (speed x 0.50)       50cm     | autopilot fly   |  1.03  1.56  0.74 |   -4.4    0.5 |   1.5  21.5  5.17 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 2: v-high=1.56[0.9,1.35] bank=21.46[0,15] 
pressure times 0.10 (speed x 0.32)       50cm     | autopilot fly   |  0.97  1.29  1.04 |   -1.5    0.4 |   0.5   3.0  1.94 |   1.0  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
pressure times 1.30 (speed x 1.14)       50cm     | autopilot fly   |  0.81  1.10  1.08 |   -1.5    0.4 |   1.0   2.9  1.76 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
pressure times 1.50 (speed x 1.22)       50cm     | autopilot fly   |  0.75  1.09  1.09 |   -1.4    0.3 |   1.2   3.6  2.16 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
pressure times 2.00 (speed x 1.41)       50cm     | autopilot fly   |  0.97  1.29  1.04 |   -1.5    0.4 |   0.5   3.0  1.94 |   1.0  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
stuck at its last reading                50cm     | autopilot fly   |  0.51  1.42  1.09 |   -2.7    1.1 |   2.1  45.8  2.66 |   1.2  -1.0 | -1.0/-1.0/-1.0/-1.0    | 3: v-low=0.51[0.7,1.1] v-high=1.42[0.9,1.35] bank=45.83[0,15] 
drifts -0.5 Pa/s                         50cm     | autopilot fly   |  0.92  1.54  1.02 |   -1.9    0.4 |   0.7   4.1  3.32 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: v-high=1.54[0.9,1.35] 
drifts +0.5 Pa/s                         50cm     | autopilot fly   |  0.49  1.59  1.23 |   -4.9    0.4 |   1.8  79.7  4.28 |   1.4  -1.0 | -1.0/-1.0/-1.0/-1.0    | 3: v-low=0.49[0.7,1.1] v-high=1.59[0.9,1.35] bank=79.72[0,15] 
drifts +2.0 Pa/s                         50cm     | autopilot fly   |  0.23  1.80  0.96 |   -8.7    1.5 |   2.9 107.6  6.87 |   1.0  -1.0 | 26.3/-1.0/27.5/-1.0 A-latched | 4: v-low=0.23[0.7,1.1] v-high=1.80[0.9,1.35] h-range=10.22[0,9] bank=107.61[0,15] 
none                                     EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.96 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: reads zero            EasyStar | autopilot fly   |  0.83  1.08  1.05 |   -1.3    0.4 |   0.5   1.5  1.94 |   0.7  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
pressure times 0.70 (speed x 0.84)       EasyStar | autopilot fly   |  1.03  1.29  1.02 |   -1.4    0.6 |   0.6   1.0  2.15 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
pressure times 0.50 (speed x 0.71)       EasyStar | autopilot fly   |  1.03  1.54  1.01 |   -1.7    0.7 |   0.9   0.8  4.08 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: v-high=1.54[0.9,1.35] 
pressure times 0.25 (speed x 0.50)       EasyStar | autopilot fly   |  0.83  1.08  1.05 |   -1.3    0.4 |   0.5   1.5  1.94 |   0.7  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
pressure times 0.10 (speed x 0.32)       EasyStar | autopilot fly   |  0.83  1.08  1.05 |   -1.3    0.4 |   0.5   1.5  1.94 |   0.7  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
pressure times 1.30 (speed x 1.14)       EasyStar | autopilot fly   |  0.80  1.04  1.07 |   -1.3    0.5 |   0.6   1.6  2.01 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
pressure times 1.50 (speed x 1.22)       EasyStar | autopilot fly   |  0.62  1.73  1.31 |   -5.9    3.2 |   2.7  77.1  3.82 |   0.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 4: v-low=0.62[0.7,1.1] v-high=1.73[0.9,1.35] h-range=9.06[0,9] bank=77.11[0,15] 
pressure times 2.00 (speed x 1.41)       EasyStar | autopilot fly   |  0.83  1.08  1.05 |   -1.3    0.4 |   0.5   1.5  1.94 |   0.7  -1.0 | -1.0/-1.0/2.0/-1.0 A-latched | 0: 
stuck at its last reading                EasyStar | autopilot fly   |  0.83  1.15  1.05 |   -1.4    0.6 |   0.8   1.4  1.91 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts -0.5 Pa/s                         EasyStar | autopilot fly   |  0.96  1.34  1.02 |   -1.5    0.6 |   0.7   1.3  2.53 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.5 Pa/s                         EasyStar | autopilot fly   |  0.57  1.71  1.17 |   -6.4    1.5 |   1.8  61.9  3.57 |   0.8  -1.0 | -1.0/-1.0/-1.0/-1.0    | 3: v-low=0.57[0.7,1.1] v-high=1.71[0.9,1.35] bank=61.87[0,15] 
drifts +2.0 Pa/s                         EasyStar | autopilot fly   |  0.43  1.71  1.60 |  -13.1    0.9 |   8.8  63.6 15.43 |   1.1  -1.0 | 45.4/-1.0/-1.0/-1.0    | 5: v-low=0.43[0.7,1.1] v-high=1.71[0.9,1.35] h-range=14.02[0,9] bank=63.55[0,15] attitude=8.75[0,8] 
```

### Airspeed: what the scale costs in speed and power

Source: `probe_speedpower.cpp`. Level flight for 120 s, seed 1.

```
./build2.sh probe_speedpower && ./probe_speedpower > out_speedpower.txt
```

`out_speedpower.txt`

```
airframe wind  tube reads   | true mean    lowest  believed | throttle    power |   height | minutes on the simulator's battery
50cm     0     -15.6 %      |     1.178     1.164     1.024 |    0.424   3.68 W |   +0.62 m | 60
50cm     0     -10.0 %      |     1.093     1.079     1.014 |    0.363   3.40 W |   +0.62 m | 65
50cm     0      -5.0 %      |     1.028     1.014     1.007 |    0.327   3.23 W |   +0.62 m | 69
50cm     0      +0.0 %      |     0.977     0.966     1.007 |    0.304   3.11 W |   +0.62 m | 71
50cm     0      +5.0 %      |     0.936     0.923     1.013 |    0.289   3.02 W |   +0.62 m | 73
50cm     0     +10.0 %      |     0.898     0.886     1.019 |    0.277   2.96 W |   +0.62 m | 75
50cm     2     -15.6 %      |     1.194     1.065     1.037 |    0.423   3.65 W |   +0.58 m | 61
50cm     2     -10.0 %      |     1.130     1.001     1.047 |    0.374   3.44 W |   +0.58 m | 65
50cm     2      -5.0 %      |     1.079     0.951     1.055 |    0.341   3.28 W |   +0.58 m | 68
50cm     2      +0.0 %      |     1.033     0.909     1.062 |    0.316   3.16 W |   +0.58 m | 70
50cm     2      +5.0 %      |     0.990     0.870     1.069 |    0.296   3.05 W |   +0.58 m | 73
50cm     2     +10.0 %      |     0.951     0.833     1.076 |    0.280   2.97 W |   +0.58 m | 75
EasyStar 0     -15.6 %      |     1.186     1.177     1.025 |    0.200  17.75 W |   +0.57 m | 82
EasyStar 0     -10.0 %      |     1.100     1.091     1.013 |    0.177  15.72 W |   +0.58 m | 93
EasyStar 0      -5.0 %      |     1.033     1.025     1.005 |    0.162  14.40 W |   +0.58 m | 102
EasyStar 0      +0.0 %      |     0.981     0.972     1.004 |    0.153  13.51 W |   +0.58 m | 108
EasyStar 0      +5.0 %      |     0.940     0.931     1.011 |    0.147  12.92 W |   +0.58 m | 113
EasyStar 0     +10.0 %      |     0.903     0.895     1.017 |    0.142  12.46 W |   +0.57 m | 118
EasyStar 2     -15.6 %      |     1.179     1.073     1.019 |    0.191  17.01 W |   +0.57 m | 86
EasyStar 2     -10.0 %      |     1.118     1.014     1.030 |    0.174  15.54 W |   +0.56 m | 94
EasyStar 2      -5.0 %      |     1.068     0.968     1.039 |    0.162  14.49 W |   +0.56 m | 101
EasyStar 2      +0.0 %      |     1.023     0.922     1.047 |    0.153  13.62 W |   +0.56 m | 107
EasyStar 2      +5.0 %      |     0.981     0.880     1.054 |    0.145  12.91 W |   +0.56 m | 113
EasyStar 2     +10.0 %      |     0.941     0.840     1.060 |    0.139  12.33 W |   +0.57 m | 119
```

### Airspeed: more reading with more throttle

Source: `probe_static.cpp`. Part 1: the 15 flights. Part 2: the autopilot's climb.

```
./build3.sh probe_static && ./probe_static 2 > out_static2.txt && ./probe_static 1 > out_static1.txt
```

`out_static2.txt`

```
The autopilot's climb, stick back for 20 s. 6 flights per line: wind 0 and 4 m/s, seeds 1-3.
airframe case                         | lowest speed / cruise  | mean throttle  | largest bank | climb        | came down
50cm     tube +0 Pa at full throttle  | 0.900 (mean 0.959)    | 0.63           |  10.4 deg    | 0.82 m/s     | 0 of 6
50cm     tube +5 Pa at full throttle  | 0.859 (mean 0.910)    | 0.60           |  10.3 deg    | 0.82 m/s     | 0 of 6
50cm     tube +10 Pa at full throttle | 0.825 (mean 0.866)    | 0.58           |  10.1 deg    | 0.82 m/s     | 0 of 6
50cm     tube +20 Pa at full throttle | 0.751 (mean 0.775)    | 0.55           |  10.6 deg    | 0.82 m/s     | 0 of 6
EasyStar tube +0 Pa at full throttle  | 0.886 (mean 0.967)    | 0.40           |   2.6 deg    | 1.35 m/s     | 0 of 6
EasyStar tube +5 Pa at full throttle  | 0.873 (mean 0.946)    | 0.40           |   2.8 deg    | 1.35 m/s     | 0 of 6
EasyStar tube +10 Pa at full throttle | 0.859 (mean 0.927)    | 0.40           |   2.9 deg    | 1.35 m/s     | 0 of 6
EasyStar tube +20 Pa at full throttle | 0.831 (mean 0.889)    | 0.39           |   3.1 deg    | 1.35 m/s     | 0 of 6
```

`out_static1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
tube +5 Pa at full throttle        50cm      0/15 |   2.24   0.81 |    5.0    2.7 |  1.26  1.44 |  2.40  2.00 | 0.818 1.036 |  -1.92   2.24   9.35 |   6.53   0.45 | 0: 
      level: lowest speed 0.818, mean 1.036, throttle 0.32 | circle: lowest speed 0.788, bank -7.4..8.3 off target
tube +10 Pa at full throttle       50cm      0/15 |   2.25   0.84 |    5.0    2.6 |  1.27  1.71 |  2.47  2.31 | 0.798 1.010 |  -1.94   2.25   8.88 |   6.62   0.46 | 0: 
      level: lowest speed 0.798, mean 1.010, throttle 0.31 | circle: lowest speed 0.837, bank -7.1..7.1 off target
tube +20 Pa at full throttle       50cm      2/15 |   2.35   0.75 |    4.9    2.7 |  1.27  2.17 |  2.60  2.55 | 0.760 0.963 |  -1.99   2.58   8.28 |   6.91   0.51 | 3: level-v-high=0.89[0.9,1.15] est-speed=0.97[0,0.9] circle-bank-most=15.60[-5,15] 
      level: lowest speed 0.760, mean 0.963, throttle 0.29 | circle: lowest speed 0.739, bank -7.5..15.6 off target
tube +5 Pa at full throttle        EasyStar  0/15 |   1.36   0.93 |    5.3    2.5 |  1.01  1.31 |  2.50  2.10 | 0.861 1.042 |  -1.71   2.52   3.03 |   3.40   0.51 | 0: 
      level: lowest speed 0.861, mean 1.042, throttle 0.16 | circle: lowest speed 0.882, bank -2.5..2.9 off target
tube +10 Pa at full throttle       EasyStar  0/15 |   1.31   0.90 |    5.1    2.5 |  1.02  1.43 |  2.51  2.15 | 0.859 1.034 |  -1.70   2.45   2.99 |   3.34   0.52 | 0: 
      level: lowest speed 0.859, mean 1.034, throttle 0.16 | circle: lowest speed 0.876, bank -2.9..2.9 off target
tube +20 Pa at full throttle       EasyStar  0/15 |   1.43   0.81 |    4.8    2.7 |  1.03  1.65 |  2.54  2.24 | 0.855 1.018 |  -1.67   2.29   2.90 |   3.26   0.53 | 0: 
      level: lowest speed 0.855, mean 1.018, throttle 0.16 | circle: lowest speed 0.864, bank -2.8..3.0 off target
```

### Airspeed: PX4's correction for the SDP3x, evaluated

Source: `px4_sdp3x.py (reads nothing; constants copied from sources/px4_airspeed.cpp)`.

```
python3 -I px4_sdp3x.py > out_px4_sdp3x.txt
```

`out_px4_sdp3x.txt`

```
true speed  true q   chip reads  software says   error   | parts of PX4's correction: pressure factor, probe, tube, inflow
  5.1 m/s    15.9 Pa    11.3 Pa    4.29 m/s   -15.8 %  | x0.953, +1.22 Pa, +0.002 Pa, +0.68 m/s   (50 cm stall)
  6.4 m/s    25.1 Pa    17.9 Pa    5.40 m/s   -15.6 %  | x0.953, +1.33 Pa, +0.002 Pa, +0.92 m/s   (50 cm cruise)
  8.4 m/s    43.2 Pa    30.5 Pa    7.06 m/s   -16.0 %  | x0.953, +1.57 Pa, +0.003 Pa, +1.32 m/s   (EasyStar stall)
 10.5 m/s    67.5 Pa    47.0 Pa    8.76 m/s   -16.6 %  | x0.953, +1.91 Pa, +0.004 Pa, +1.77 m/s   (EasyStar cruise)
 13.0 m/s   103.5 Pa    70.9 Pa   10.76 m/s   -17.3 %  | x0.953, +2.44 Pa, +0.005 Pa, +2.31 m/s   (fast)

The same at 6.4 m/s for other conditions:
  0.2 m of tube, sea level, 15 C               chip reads  17.9 Pa, software says  5.40 m/s, -15.6 %
  0.05 m of tube                               chip reads  17.9 Pa, software says  5.40 m/s, -15.6 %
  0.5 m of tube                                chip reads  17.9 Pa, software says  5.40 m/s, -15.6 %
  966 hPa (the chip's calibration pressure)    chip reads  16.7 Pa, software says  5.23 m/s, -18.3 %
  30 C                                         chip reads  17.5 Pa, software says  5.35 m/s, -16.4 %
  0 C                                          chip reads  18.2 Pa, software says  5.45 m/s, -14.8 %

Without the probe term and without the inflow term (a wide open tube, where neither applies):
   5.1 m/s: chip reads  16.7 Pa, software says  5.22 m/s,  +2.4 %
   6.4 m/s: chip reads  26.3 Pa, software says  6.55 m/s,  +2.4 %
   8.4 m/s: chip reads  45.3 Pa, software says  8.60 m/s,  +2.4 %
```

### Faults over 20 flights

Source: `probe_faults.cpp`. Columns: flights that miss a band of the test / are on the ground / reached the supervisor's fallback; flights in which the estimator stopped trusting a sensor (and the earliest time) and in which it never did; lowest true speed as a share of cruise and flights below 0.8; largest bank and flights beyond 45 degrees; largest height range and attitude error.

```
./build3.sh probe_faults && ./probe_faults 1 > out_faults1.txt && ./probe_faults 2 > out_faults2.txt
```

`out_faults1.txt`

```
20 flights per line, watched for 120 s after the fault.
fault                              airframe | miss  down  fallb | flagged by estimator  never | lowest v    | worst bank  | height range m, attitude error deg
                                            | bands             |                             | and <0.8    | and >45 deg |
none                               50cm     |  3/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.80  1/20 |   8.1  0/20 |   4.0   2.6
airspeed: simulator's zero         50cm     |  5/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.73  2/20 |  10.0  0/20 |   5.0   1.8
airspeed: stuck                    50cm     | 14/20  3/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.00 13/20 |  83.3  6/20 |  30.5   2.5
airspeed: pressure x 1.3           50cm     |  3/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.67 10/20 |  22.8  0/20 |   3.7   2.9
airspeed: pressure x 1.5           50cm     | 11/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.55 15/20 |  69.8  4/20 |   4.4   2.5
airspeed: pressure x 0.5           50cm     | 20/20  1/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.00  1/20 |  11.1  0/20 |  29.1   2.1
barometer: simulator's silent      50cm     |  3/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.80  0/20 |   8.0  0/20 |   9.6   2.6
barometer: stuck                   50cm     | 14/20  2/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.00  2/20 |   7.4  0/20 | 112.0   2.6
GNSS: simulator's silent           50cm     |  3/20  0/20  0/20 | 20/20 (first  1.9 s)  0/20 |  0.78  3/20 |   9.5  0/20 |   3.7   4.5
GNSS: repeats its last fix         50cm     |  6/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.73  3/20 |  21.8  0/20 |   4.1   7.6
compass: simulator's silent        50cm     |  3/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.80  0/20 |   8.1  0/20 |   4.0   2.6
compass: stuck                     50cm     | 11/20  0/20  0/20 |  6/20 (first 77.8 s) 14/20 |  0.80  0/20 |  12.0  0/20 |   4.1  13.9
gyro: roll offset jumps 2 deg/s    50cm     | 20/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.82  0/20 |  12.2  0/20 |   4.7  12.6
gyro: roll offset jumps 5 deg/s    50cm     | 20/20  0/20  0/20 | 20/20 (first  5.2 s)  0/20 |  0.74  2/20 |  16.7  0/20 |   7.2  25.1
```

`out_faults2.txt`

```
20 flights per line, watched for 120 s after the fault.
fault                              airframe | miss  down  fallb | flagged by estimator  never | lowest v    | worst bank  | height range m, attitude error deg
                                            | bands             |                             | and <0.8    | and >45 deg |
none                               EasyStar |  0/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.81  0/20 |   2.7  0/20 |   4.0   1.7
airspeed: simulator's zero         EasyStar |  2/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.73  5/20 |  50.7  2/20 |   7.3   1.6
airspeed: stuck                    EasyStar | 14/20  6/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.00 12/20 |  62.1  7/20 |  31.2   6.0
airspeed: pressure x 1.3           EasyStar |  1/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.54  8/20 |  78.8  1/20 |  10.8   2.1
airspeed: pressure x 1.5           EasyStar | 10/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.33 15/20 |  82.8 10/20 |  11.7   3.0
airspeed: pressure x 0.5           EasyStar | 20/20  0/20  0/20 |  1/20 (first  2.1 s) 19/20 |  0.74  1/20 |  48.8  1/20 |   6.7   1.8
barometer: simulator's silent      EasyStar |  1/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.81  0/20 |   2.7  0/20 |   9.3   1.7
barometer: stuck                   EasyStar | 14/20  3/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.00  3/20 |   2.7  0/20 |  33.8   1.7
GNSS: simulator's silent           EasyStar |  1/20  0/20  0/20 | 20/20 (first  1.9 s)  0/20 |  0.79  2/20 |   4.5  0/20 |   4.2   3.5
GNSS: repeats its last fix         EasyStar |  5/20  0/20  0/20 |  2/20 (first 19.1 s) 18/20 |  0.74  2/20 |  19.0  0/20 |   5.3   8.3
compass: simulator's silent        EasyStar |  0/20  0/20  0/20 | 20/20 (first  2.0 s)  0/20 |  0.81  0/20 |   2.8  0/20 |   4.1   1.6
compass: stuck                     EasyStar |  8/20  0/20  0/20 |  7/20 (first 67.9 s) 13/20 |  0.81  0/20 |  13.5  0/20 |   4.3  17.0
gyro: roll offset jumps 2 deg/s    EasyStar | 20/20  0/20  0/20 |  0/20 (first -1.0 s) 20/20 |  0.79  1/20 |   8.5  0/20 |   3.8  10.7
gyro: roll offset jumps 5 deg/s    EasyStar | 20/20  0/20  0/20 | 20/20 (first  5.5 s)  0/20 |  0.69  1/20 |  53.5  1/20 |   6.2  23.9
```

### Timing in the simulator

Source: `probe_timing.cpp`. A step on the stick, and a step in the gyro reading, at every phase of the frame clocks.

```
./build.sh probe_timing && ./probe_timing > out_timing.txt
```

`out_timing.txt`

```
Delays in the simulator. Mean over the phases of the event against the simulator's clock (lowest..highest).
stick step, pilot flies (20 phases)          50cm     | command changes after 10.5 ms ( 1..20) | surface at 10 % after  14.5 ( 5..24), 50 % after  37.5 (28..47), 63 % after  49.5 ms (40..59)
gyro step, autopilot flies (10 phases)       50cm     | command changes after 10.5 ms ( 6..15) | surface at 10 % after  14.5 (10..19), 50 % after  35.5 (32..39), 63 % after  45.0 ms (41..49)
stick step, pilot flies (20 phases)          EasyStar | command changes after 10.5 ms ( 1..20) | surface at 10 % after  14.5 ( 5..24), 50 % after  37.5 (28..47), 63 % after  49.5 ms (40..59)
gyro step, autopilot flies (10 phases)       EasyStar | command changes after 10.5 ms ( 6..15) | surface at 10 % after  14.5 (10..19), 50 % after  35.5 (31..40), 63 % after  44.5 ms (40..49)
```

### Servo chain

Source: `probe_servo.cpp`. Parts 1 and 2: pure delay. 3: pulse period and other lags. 4: rate limit and dead band. 5: play. 6: a likely chain.

```
./build.sh probe_servo && for p in 1 2 3 4 5 6; do ./probe_servo $p > out_servo$p.txt; done
```

`out_servo1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
baseline (40 ms lag)               50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
      level flight, worst flight: roll rate sd 28.93 deg/s, rudder sd 2.28 deg, aileron sd 0.00 deg, bank mean -0.23..0.94 deg | circle bank -7.3..8.0 deg off target, circle lowest speed 0.846
+ 10 ms of pure delay              50cm      0/15 |   2.25   0.87 |    5.0    2.4 |  1.25  1.30 |  2.27  1.95 | 0.837 1.064 |  -1.93   2.25  10.52 |   6.59   0.43 | 0: 
      level flight, worst flight: roll rate sd 31.94 deg/s, rudder sd 2.54 deg, aileron sd 0.00 deg, bank mean -0.24..0.94 deg | circle bank -7.8..8.8 deg off target, circle lowest speed 0.848
+ 20 ms of pure delay              50cm      0/15 |   2.26   0.86 |    5.0    2.4 |  1.25  1.30 |  2.26  1.94 | 0.836 1.064 |  -1.95   2.25  11.13 |   6.80   0.44 | 0: 
      level flight, worst flight: roll rate sd 35.03 deg/s, rudder sd 2.82 deg, aileron sd 0.00 deg, bank mean -0.26..0.95 deg | circle bank -8.3..10.1 deg off target, circle lowest speed 0.850
+ 40 ms of pure delay              50cm      0/15 |   2.26   0.87 |    5.0    2.3 |  1.25  1.30 |  2.27  1.95 | 0.829 1.064 |  -2.05   2.25  11.21 |   7.42   0.45 | 0: 
      level flight, worst flight: roll rate sd 43.04 deg/s, rudder sd 3.55 deg, aileron sd 0.00 deg, bank mean -0.26..0.96 deg | circle bank -11.6..15.0 deg off target, circle lowest speed 0.859
baseline (40 ms lag)               EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
      level flight, worst flight: roll rate sd 3.53 deg/s, rudder sd 0.45 deg, aileron sd 0.39 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
+ 10 ms of pure delay              EasyStar  0/15 |   1.44   0.96 |    5.4    2.6 |  1.00  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.11 |   3.49   0.51 | 0: 
      level flight, worst flight: roll rate sd 3.61 deg/s, rudder sd 0.46 deg, aileron sd 0.40 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
+ 20 ms of pure delay              EasyStar  0/15 |   1.43   0.96 |    5.4    2.6 |  1.00  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.72   2.58   3.13 |   3.54   0.52 | 0: 
      level flight, worst flight: roll rate sd 3.70 deg/s, rudder sd 0.46 deg, aileron sd 0.40 deg, bank mean -0.70..0.98 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.888
+ 40 ms of pure delay              EasyStar  0/15 |   1.42   0.96 |    5.4    2.6 |  1.00  1.37 |  2.48  2.06 | 0.863 1.050 |  -1.72   2.58   3.20 |   3.64   0.53 | 0: 
      level flight, worst flight: roll rate sd 3.90 deg/s, rudder sd 0.47 deg, aileron sd 0.42 deg, bank mean -0.71..0.98 deg | circle bank -2.6..2.9 deg off target, circle lowest speed 0.888
```

`out_servo2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
+ 60 ms of pure delay              50cm      4/15 |   3.89   0.92 |    5.0    2.7 |  1.25  1.22 |  2.27  1.96 | 0.670 1.064 |  -2.42   2.29  53.29 |  29.79   1.77 | 9: level-bank-left=-9.37[-9,5] level-bank-right=9.41[-5,9] level-v-high=1.57[0.9,1.47] level-bank-left=-53.29[-13,5] level-bank-right=48.03[-5,13] level-bank-left=-50.78[-13,5] level-bank-right=35.33[-5,13] level-bank-left=-17.65[-13,5] level-bank-right=13.88[-5,13] 
      level flight, worst flight: roll rate sd 103.26 deg/s, rudder sd 8.57 deg, aileron sd 0.00 deg, bank mean -0.79..0.96 deg | circle bank -12.7..13.3 deg off target, circle lowest speed 0.883
+ 80 ms of pure delay              50cm      9/15 |   5.17   2.51 |    5.0    3.0 |  1.25  1.32 |  2.26  1.96 | 0.626 1.068 |  -4.22   2.96 101.75 |  58.80   4.11 | 31: level-v-low=0.68[0.73,1.1] level-v-high=1.39[0.9,1.31] level-bank-left=-54.26[-9,5] level-bank-right=33.54[-5,9] level-bank-left=-11.72[-9,5] level-bank-right=11.62[-5,9] circle-bank-least=-15.78[-10,5] circle-bank-most=11.77[-5,10] level-v-high=1.40[0.9,1.31] level-bank-left=-90.51[-9,5] level-bank-right=46.13[-5,9] est-attitud
      level flight, worst flight: roll rate sd 173.04 deg/s, rudder sd 11.81 deg, aileron sd 0.00 deg, bank mean -4.47..3.86 deg | circle bank -109.3..83.8 deg off target, circle lowest speed 0.714
+ 120 ms of pure delay             50cm      8/15 |   4.26   1.36 |    5.3    2.3 |  1.25  1.26 |  2.17  1.93 | 0.575 1.074 |  -4.53   2.31 113.28 |  60.14   3.78 | 22: level-v-high=1.46[0.9,1.31] level-bank-left=-100.93[-9,5] level-bank-right=61.09[-5,9] level-bank-left=-18.45[-9,5] level-bank-right=17.42[-5,9] circle-bank-least=-37.65[-10,5] circle-bank-most=74.69[-5,10] level-bank-left=-14.17[-9,5] level-bank-right=14.75[-5,9] level-bank-left=-12.38[-9,5] level-bank-right=12.66[-5,9] level-v
      level flight, worst flight: roll rate sd 180.83 deg/s, rudder sd 11.98 deg, aileron sd 0.00 deg, bank mean -8.52..3.49 deg | circle bank -113.1..74.7 deg off target, circle lowest speed 0.776
+ 160 ms of pure delay             50cm      5/15 |   2.61   0.92 |    5.1    2.3 |  1.25  1.28 |  2.34  1.94 | 0.795 1.064 |  -1.89   2.21  46.32 |  16.28   0.73 | 9: circle-bank-most=10.01[-5,10] level-bank-left=-14.98[-9,5] level-bank-right=15.27[-5,9] circle-bank-least=-19.05[-15,5] circle-bank-most=18.20[-5,15] level-bank-right=14.18[-5,13] circle-bank-most=16.31[-5,15] level-bank-left=-46.32[-13,5] level-bank-right=34.71[-5,13] 
      level flight, worst flight: roll rate sd 70.19 deg/s, rudder sd 6.44 deg, aileron sd 0.00 deg, bank mean -0.30..0.98 deg | circle bank -19.0..18.2 deg off target, circle lowest speed 0.856
+ 60 ms of pure delay              EasyStar  0/15 |   1.40   0.95 |    5.3    2.6 |  1.00  1.37 |  2.48  2.06 | 0.862 1.050 |  -1.72   2.58   3.29 |   3.75   0.54 | 0: 
      level flight, worst flight: roll rate sd 4.15 deg/s, rudder sd 0.49 deg, aileron sd 0.45 deg, bank mean -0.72..0.98 deg | circle bank -2.6..3.0 deg off target, circle lowest speed 0.889
+ 80 ms of pure delay              EasyStar  0/15 |   1.38   0.95 |    5.3    2.6 |  1.00  1.38 |  2.48  2.04 | 0.862 1.050 |  -1.72   2.58   3.39 |   3.87   0.56 | 0: 
      level flight, worst flight: roll rate sd 4.43 deg/s, rudder sd 0.50 deg, aileron sd 0.48 deg, bank mean -0.72..0.98 deg | circle bank -2.6..3.1 deg off target, circle lowest speed 0.889
+ 120 ms of pure delay             EasyStar  0/15 |   1.33   0.95 |    5.2    2.7 |  1.00  1.38 |  2.47  2.04 | 0.861 1.050 |  -1.71   2.58   3.54 |   4.15   0.60 | 0: 
      level flight, worst flight: roll rate sd 5.09 deg/s, rudder sd 0.53 deg, aileron sd 0.55 deg, bank mean -0.74..0.98 deg | circle bank -2.8..3.5 deg off target, circle lowest speed 0.890
+ 160 ms of pure delay             EasyStar  0/15 |   1.30   0.95 |    5.2    2.7 |  1.00  1.38 |  2.46  2.05 | 0.861 1.050 |  -1.72   2.58   3.70 |   4.49   0.65 | 0: 
      level flight, worst flight: roll rate sd 5.83 deg/s, rudder sd 0.57 deg, aileron sd 0.64 deg, bank mean -0.77..0.98 deg | circle bank -3.0..4.1 deg off target, circle lowest speed 0.890
```

`out_servo3.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
pulses every 20 ms                 50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.27  1.95 | 0.837 1.064 |  -1.92   2.25  10.01 |   6.53   0.43 | 0: 
      level flight, worst flight: roll rate sd 30.35 deg/s, rudder sd 2.40 deg, aileron sd 0.00 deg, bank mean -0.23..0.94 deg | circle bank -7.5..8.4 deg off target, circle lowest speed 0.846
pulses every 20 ms + 4 ms + 4 ms   50cm      0/15 |   2.25   0.87 |    5.0    2.4 |  1.25  1.30 |  2.26  1.95 | 0.836 1.064 |  -1.93   2.25  10.73 |   6.59   0.43 | 0: 
      level flight, worst flight: roll rate sd 32.76 deg/s, rudder sd 2.60 deg, aileron sd 0.00 deg, bank mean -0.24..0.94 deg | circle bank -8.0..9.1 deg off target, circle lowest speed 0.848
lag 10 ms instead of 40 ms         50cm      0/15 |   2.22   0.87 |    5.1    2.4 |  1.25  1.30 |  2.29  1.94 | 0.844 1.064 |  -1.89   2.24   7.41 |   6.26   0.42 | 0: 
      level flight, worst flight: roll rate sd 23.66 deg/s, rudder sd 2.12 deg, aileron sd 0.00 deg, bank mean -0.20..0.93 deg | circle bank -6.8..6.2 deg off target, circle lowest speed 0.845
lag 80 ms instead of 40 ms         50cm      0/15 |   2.25   0.86 |    5.0    2.3 |  1.25  1.30 |  2.28  1.94 | 0.837 1.064 |  -1.93   2.26   9.42 |   6.79   0.45 | 0: 
      level flight, worst flight: roll rate sd 28.96 deg/s, rudder sd 1.80 deg, aileron sd 0.00 deg, bank mean -0.25..0.95 deg | circle bank -8.3..9.2 deg off target, circle lowest speed 0.847
lag 150 ms instead of 40 ms        50cm      0/15 |   2.26   0.87 |    5.0    2.2 |  1.25  1.30 |  2.29  1.93 | 0.839 1.063 |  -1.91   2.28   8.11 |   7.36   0.48 | 0: 
      level flight, worst flight: roll rate sd 25.30 deg/s, rudder sd 1.09 deg, aileron sd 0.00 deg, bank mean -0.26..0.95 deg | circle bank -9.1..8.0 deg off target, circle lowest speed 0.844
pulses every 20 ms                 EasyStar  0/15 |   1.44   0.96 |    5.4    2.6 |  1.00  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.09 |   3.46   0.51 | 0: 
      level flight, worst flight: roll rate sd 3.57 deg/s, rudder sd 0.46 deg, aileron sd 0.39 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
pulses every 20 ms + 4 ms + 4 ms   EasyStar  0/15 |   1.43   0.96 |    5.4    2.6 |  1.00  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.72   2.58   3.11 |   3.49   0.51 | 0: 
      level flight, worst flight: roll rate sd 3.64 deg/s, rudder sd 0.46 deg, aileron sd 0.40 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
lag 10 ms instead of 40 ms         EasyStar  0/15 |   1.48   0.96 |    5.5    2.6 |  1.01  1.36 |  2.50  2.08 | 0.864 1.050 |  -1.73   2.57   3.01 |   3.33   0.49 | 0: 
      level flight, worst flight: roll rate sd 3.33 deg/s, rudder sd 0.45 deg, aileron sd 0.39 deg, bank mean -0.69..0.99 deg | circle bank -2.5..2.7 deg off target, circle lowest speed 0.887
lag 80 ms instead of 40 ms         EasyStar  0/15 |   1.42   0.95 |    5.4    2.6 |  1.00  1.37 |  2.48  2.06 | 0.863 1.050 |  -1.72   2.58   3.21 |   3.61   0.52 | 0: 
      level flight, worst flight: roll rate sd 3.84 deg/s, rudder sd 0.44 deg, aileron sd 0.38 deg, bank mean -0.71..0.98 deg | circle bank -2.6..2.9 deg off target, circle lowest speed 0.888
lag 150 ms instead of 40 ms        EasyStar  0/15 |   1.38   0.95 |    5.3    2.6 |  1.00  1.38 |  2.48  2.04 | 0.861 1.050 |  -1.72   2.59   3.50 |   3.92   0.56 | 0: 
      level flight, worst flight: roll rate sd 4.38 deg/s, rudder sd 0.41 deg, aileron sd 0.36 deg, bank mean -0.73..0.98 deg | circle bank -2.8..3.3 deg off target, circle lowest speed 0.889
```

`out_servo4.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
surface rate limit 300 deg/s       50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
      level flight, worst flight: roll rate sd 28.93 deg/s, rudder sd 2.28 deg, aileron sd 0.00 deg, bank mean -0.23..0.94 deg | circle bank -7.3..8.0 deg off target, circle lowest speed 0.846
surface rate limit 120 deg/s       50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
      level flight, worst flight: roll rate sd 28.94 deg/s, rudder sd 2.28 deg, aileron sd 0.00 deg, bank mean -0.23..0.94 deg | circle bank -7.3..8.0 deg off target, circle lowest speed 0.846
surface rate limit 60 deg/s        50cm      0/15 |   2.25   0.87 |    5.0    2.3 |  1.25  1.30 |  2.27  1.93 | 0.836 1.064 |  -1.91   2.25   9.73 |   6.53   0.43 | 0: 
      level flight, worst flight: roll rate sd 28.63 deg/s, rudder sd 2.11 deg, aileron sd 0.00 deg, bank mean -0.22..0.94 deg | circle bank -7.1..8.7 deg off target, circle lowest speed 0.846
dead band +-0.25 deg of surface    50cm      0/15 |   2.34   0.86 |    5.0    2.3 |  1.25  1.30 |  2.30  1.95 | 0.839 1.064 |  -1.92   2.30  10.02 |   7.62   0.49 | 0: 
      level flight, worst flight: roll rate sd 28.82 deg/s, rudder sd 2.28 deg, aileron sd 0.00 deg, bank mean -0.23..0.85 deg | circle bank -7.5..8.3 deg off target, circle lowest speed 0.848
dead band +-0.50 deg of surface    50cm      0/15 |   2.45   0.87 |    5.3    2.2 |  1.25  1.31 |  2.28  1.94 | 0.803 1.064 |  -2.07   2.34  10.77 |   8.87   0.54 | 0: 
      level flight, worst flight: roll rate sd 28.67 deg/s, rudder sd 2.30 deg, aileron sd 0.00 deg, bank mean -0.35..0.62 deg | circle bank -7.5..8.7 deg off target, circle lowest speed 0.829
dead band +-1.00 deg of surface    50cm      0/15 |   2.54   0.89 |    5.2    2.4 |  1.25  1.26 |  2.08  1.92 | 0.744 1.064 |  -2.37   2.31   9.70 |  10.96   0.58 | 0: 
      level flight, worst flight: roll rate sd 28.69 deg/s, rudder sd 2.34 deg, aileron sd 0.00 deg, bank mean -0.22..0.63 deg | circle bank -7.7..8.3 deg off target, circle lowest speed 0.835
surface rate limit 300 deg/s       EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
      level flight, worst flight: roll rate sd 3.53 deg/s, rudder sd 0.45 deg, aileron sd 0.39 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
surface rate limit 120 deg/s       EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
      level flight, worst flight: roll rate sd 3.53 deg/s, rudder sd 0.45 deg, aileron sd 0.39 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
surface rate limit 60 deg/s        EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
      level flight, worst flight: roll rate sd 3.53 deg/s, rudder sd 0.45 deg, aileron sd 0.39 deg, bank mean -0.70..0.99 deg | circle bank -2.5..2.8 deg off target, circle lowest speed 0.887
dead band +-0.25 deg of surface    EasyStar  0/15 |   1.41   0.95 |    5.4    2.6 |  1.00  1.36 |  2.48  2.08 | 0.859 1.050 |  -1.72   2.59   3.15 |   3.85   0.55 | 0: 
      level flight, worst flight: roll rate sd 3.81 deg/s, rudder sd 0.42 deg, aileron sd 0.39 deg, bank mean -0.73..0.87 deg | circle bank -2.6..2.9 deg off target, circle lowest speed 0.887
dead band +-0.50 deg of surface    EasyStar  0/15 |   1.34   0.95 |    5.3    2.6 |  1.00  1.29 |  2.45  2.17 | 0.855 1.050 |  -1.73   2.63   3.27 |   4.42   0.62 | 0: 
      level flight, worst flight: roll rate sd 4.42 deg/s, rudder sd 0.36 deg, aileron sd 0.36 deg, bank mean -0.73..0.68 deg | circle bank -3.2..3.3 deg off target, circle lowest speed 0.884
dead band +-1.00 deg of surface    EasyStar  0/15 |   1.63   0.93 |    5.6    2.4 |  1.00  1.37 |  2.44  1.95 | 0.842 1.050 |  -1.72   2.65   3.89 |   5.80   0.80 | 0: 
      level flight, worst flight: roll rate sd 5.40 deg/s, rudder sd 0.23 deg, aileron sd 0.43 deg, bank mean -0.45..0.57 deg | circle bank -4.1..4.5 deg off target, circle lowest speed 0.894
```

`out_servo5.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
play 0.5 deg of surface in total   50cm      0/15 |   2.36   0.85 |    5.0    2.3 |  1.25  1.30 |  2.27  1.95 | 0.839 1.064 |  -1.94   2.31  10.34 |   8.02   0.51 | 0: 
      level flight, worst flight: roll rate sd 29.85 deg/s, rudder sd 2.34 deg, aileron sd 0.00 deg, bank mean -0.21..0.82 deg | circle bank -8.1..8.8 deg off target, circle lowest speed 0.839
play 1.0 deg of surface in total   50cm      0/15 |   2.42   0.87 |    5.1    2.3 |  1.25  1.31 |  2.28  1.92 | 0.793 1.064 |  -2.10   2.35  11.15 |   9.31   0.57 | 0: 
      level flight, worst flight: roll rate sd 29.95 deg/s, rudder sd 2.31 deg, aileron sd 0.00 deg, bank mean -0.29..0.69 deg | circle bank -7.9..9.3 deg off target, circle lowest speed 0.825
play 2.0 deg of surface in total   50cm      0/15 |   2.56   0.90 |    5.5    2.5 |  1.25  1.25 |  2.07  1.92 | 0.741 1.064 |  -2.46   2.36   9.61 |  11.83   0.63 | 0: 
      level flight, worst flight: roll rate sd 30.46 deg/s, rudder sd 2.29 deg, aileron sd 0.00 deg, bank mean -0.35..0.71 deg | circle bank -8.8..9.2 deg off target, circle lowest speed 0.823
play 4.0 deg of surface in total   50cm      7/15 |   2.27   0.84 |    5.0    3.0 |  1.25  1.22 |  2.11  1.94 | 0.707 1.066 |  -2.65   2.19  10.82 |   9.80   0.55 | 7: circle-bank-least=-5.26[-5,5] level-v-high=1.32[0.9,1.31] level-v-high=1.38[0.9,1.31] level-v-high=1.50[0.9,1.47] level-v-high=1.51[0.9,1.47] level-v-high=1.48[0.9,1.47] level-v-high=1.49[0.9,1.47] 
      level flight, worst flight: roll rate sd 27.16 deg/s, rudder sd 1.77 deg, aileron sd 0.00 deg, bank mean -0.33..0.57 deg | circle bank -9.4..8.2 deg off target, circle lowest speed 0.810
play 0.5 deg of surface in total   EasyStar  0/15 |   1.39   0.95 |    5.3    2.6 |  1.00  1.35 |  2.47  2.10 | 0.858 1.050 |  -1.73   2.60   3.24 |   4.04   0.58 | 0: 
      level flight, worst flight: roll rate sd 4.16 deg/s, rudder sd 0.41 deg, aileron sd 0.39 deg, bank mean -0.73..0.81 deg | circle bank -2.8..3.1 deg off target, circle lowest speed 0.888
play 1.0 deg of surface in total   EasyStar  0/15 |   1.30   0.95 |    5.2    2.6 |  1.00  1.28 |  2.43  2.21 | 0.852 1.050 |  -1.74   2.64   3.33 |   4.75   0.65 | 0: 
      level flight, worst flight: roll rate sd 4.83 deg/s, rudder sd 0.35 deg, aileron sd 0.35 deg, bank mean -0.68..0.62 deg | circle bank -3.3..3.4 deg off target, circle lowest speed 0.883
play 2.0 deg of surface in total   EasyStar  0/15 |   1.51   0.96 |    5.3    2.5 |  1.00  1.44 |  2.43  1.95 | 0.838 1.051 |  -1.87   2.66   4.12 |   6.07   0.85 | 0: 
      level flight, worst flight: roll rate sd 5.63 deg/s, rudder sd 0.29 deg, aileron sd 0.48 deg, bank mean -0.56..0.61 deg | circle bank -3.9..4.9 deg off target, circle lowest speed 0.896
play 4.0 deg of surface in total   EasyStar  5/15 |   2.17   1.20 |    5.2    2.6 |  1.01  1.28 |  2.83  2.39 | 0.804 1.052 |  -1.98   3.26   8.26 |   9.63   1.31 | 16: level-bank-left=-5.73[-5,5] level-bank-right=5.28[-5,5] circle-bank-least=-5.10[-5,5] circle-bank-most=7.74[-5,5] level-bank-left=-5.54[-5,5] level-bank-right=6.75[-5,5] circle-bank-least=-5.06[-5,5] circle-bank-most=7.41[-5,5] circle-bank-most=7.41[-5,5] level-bank-left=-6.65[-5,5] level-bank-right=5.53[-5,5] circle-bank-least=
      level flight, worst flight: roll rate sd 6.53 deg/s, rudder sd 0.30 deg, aileron sd 0.96 deg, bank mean -0.50..0.51 deg | circle bank -7.8..10.7 deg off target, circle lowest speed 0.825
```

`out_servo6.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
likely chain, good servo           50cm      0/15 |   2.61   0.91 |    5.2    2.2 |  1.25  1.28 |  2.26  1.93 | 0.798 1.064 |  -2.26   2.25  10.94 |   9.92   0.57 | 0: 
      level flight, worst flight: roll rate sd 29.73 deg/s, rudder sd 2.65 deg, aileron sd 0.00 deg, bank mean -0.41..0.68 deg | circle bank -8.2..8.8 deg off target, circle lowest speed 0.846
likely chain, poor servo           50cm      3/15 |   2.43   0.79 |    5.2    2.4 |  1.25  1.29 |  2.29  1.94 | 0.681 1.065 |  -2.35   2.40   9.97 |  12.38   0.59 | 3: level-v-high=1.51[0.9,1.47] level-v-high=1.48[0.9,1.47] level-v-high=1.47[0.9,1.47] 
      level flight, worst flight: roll rate sd 33.99 deg/s, rudder sd 2.92 deg, aileron sd 0.00 deg, bank mean -0.31..1.12 deg | circle bank -10.1..9.6 deg off target, circle lowest speed 0.785
likely chain, good servo           EasyStar  0/15 |   1.30   0.94 |    5.2    2.5 |  1.00  1.28 |  2.39  2.20 | 0.851 1.050 |  -1.72   2.64   3.78 |   5.14   0.70 | 0: 
      level flight, worst flight: roll rate sd 4.95 deg/s, rudder sd 0.30 deg, aileron sd 0.34 deg, bank mean -0.60..0.58 deg | circle bank -3.4..3.6 deg off target, circle lowest speed 0.891
likely chain, poor servo           EasyStar  6/15 |   1.94   0.95 |    5.2    2.5 |  1.00  1.34 |  2.30  2.00 | 0.823 1.052 |  -1.75   2.99  16.63 |   7.51   1.02 | 11: level-bank-left=-5.13[-5,5] circle-bank-most=6.00[-5,5] level-bank-right=5.24[-5,5] circle-bank-most=5.19[-5,5] circle-bank-most=5.60[-5,5] level-bank-left=-5.18[-5,5] circle-bank-most=5.23[-5,5] level-bank-left=-5.37[-5,5] circle-bank-most=5.31[-5,5] level-bank-left=-16.63[-13,5] level-bank-right=-5.56[-5,13] 
      level flight, worst flight: roll rate sd 5.78 deg/s, rudder sd 0.28 deg, aileron sd 0.70 deg, bank mean -10.88..0.63 deg | circle bank -5.6..7.4 deg off target, circle lowest speed 0.898
```

### Delay margin of the 50 cm glider, and the rescue under errors

Source: `probe_delay50.cpp`.

```
./build2.sh probe_delay50 && ./probe_delay50 1 > out_delay50_1.txt && ./probe_delay50 2 > out_delay50_2.txt
```

`out_delay50_1.txt`

```
50 cm glider           | wind 0: rollSD  bank  missed       | wind 2: rollSD  bank  missed       | wind 4: rollSD  bank  missed      
+  0 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   14.8 deg/s    4.6 deg  0 of 5 flights |   28.9 deg/s    9.6 deg  0 of 5 flights |
+ 10 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   16.5 deg/s    5.0 deg  0 of 5 flights |   31.9 deg/s   10.5 deg  0 of 5 flights |
+ 20 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   18.8 deg/s    5.2 deg  0 of 5 flights |   35.0 deg/s   11.1 deg  0 of 5 flights |
+ 30 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   21.9 deg/s    5.6 deg  0 of 5 flights |   38.6 deg/s   11.0 deg  0 of 5 flights |
+ 40 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   27.5 deg/s    6.4 deg  0 of 5 flights |   43.0 deg/s   11.2 deg  0 of 5 flights |
+ 50 ms of pure delay  |    0.1 deg/s    1.2 deg  0 of 5 flights |   37.3 deg/s    7.9 deg  0 of 5 flights |   52.9 deg/s   14.0 deg  3 of 5 flights |
+ 60 ms of pure delay  |    0.2 deg/s    1.2 deg  0 of 5 flights |   41.3 deg/s    9.4 deg  1 of 5 flights |  103.3 deg/s   53.3 deg  3 of 5 flights |
+ 70 ms of pure delay  |    0.2 deg/s    1.2 deg  0 of 5 flights |   47.1 deg/s   12.4 deg  2 of 5 flights |  115.8 deg/s   79.1 deg  4 of 5 flights |
```

`out_delay50_2.txt`

```
rescue, right (the test)                 50cm     | recovered from   50.6 deg | bank after 4 s  32.7 | height lost   1.6 m | speed  5.5.. 8.7 m/s | peak rate   132 deg/s,  1.7 g | attitude error   1.4 deg | bands missed 0
  + 20 ms of pure delay                  50cm     | recovered from   50.3 deg | bank after 4 s  33.1 | height lost   1.6 m | speed  5.5.. 8.7 m/s | peak rate   136 deg/s,  1.7 g | attitude error   1.4 deg | bands missed 0
  + 40 ms of pure delay                  50cm     | recovered from   50.3 deg | bank after 4 s  33.3 | height lost   1.6 m | speed  5.5.. 8.7 m/s | peak rate   131 deg/s,  1.8 g | attitude error   1.4 deg | bands missed 0
  surface rate limit 150 deg/s           50cm     | recovered from   50.9 deg | bank after 4 s  32.6 | height lost   1.7 m | speed  5.5.. 8.9 m/s | peak rate   108 deg/s,  1.8 g | attitude error   1.4 deg | bands missed 0
  play 2 deg                             50cm     | recovered from   50.3 deg | bank after 4 s  34.3 | height lost   2.5 m | speed  5.7.. 9.8 m/s | peak rate   102 deg/s,  1.9 g | attitude error   1.6 deg | bands missed 0
  tube reads +10 % of speed              50cm     | recovered from   50.6 deg | bank after 4 s  33.0 | height lost   1.7 m | speed  5.5.. 8.7 m/s | peak rate   123 deg/s,  1.7 g | attitude error   1.2 deg | bands missed 0
  hand sways 2 deg/s before the throw    50cm     | recovered from   51.1 deg | bank after 4 s  32.8 | height lost   1.7 m | speed  5.5.. 8.8 m/s | peak rate   136 deg/s,  1.7 g | attitude error   1.5 deg | bands missed 0
rescue, left (the test)                  50cm     | recovered from  -50.6 deg | bank after 4 s  32.7 | height lost   1.7 m | speed  5.5.. 8.3 m/s | peak rate   131 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  + 20 ms of pure delay                  50cm     | recovered from  -50.4 deg | bank after 4 s  33.1 | height lost   1.7 m | speed  5.4.. 8.3 m/s | peak rate   141 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  + 40 ms of pure delay                  50cm     | recovered from  -50.0 deg | bank after 4 s  33.2 | height lost   1.7 m | speed  5.4.. 8.3 m/s | peak rate   149 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  surface rate limit 150 deg/s           50cm     | recovered from  -50.0 deg | bank after 4 s  32.7 | height lost   1.7 m | speed  5.4.. 8.4 m/s | peak rate   130 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  play 2 deg                             50cm     | recovered from  -50.4 deg | bank after 4 s  33.4 | height lost   2.2 m | speed  5.8.. 8.9 m/s | peak rate    95 deg/s,  1.7 g | attitude error   2.5 deg | bands missed 0
  tube reads +10 % of speed              50cm     | recovered from  -50.6 deg | bank after 4 s  32.8 | height lost   1.8 m | speed  5.5.. 8.2 m/s | peak rate   125 deg/s,  1.6 g | attitude error   2.0 deg | bands missed 0
  hand sways 2 deg/s before the throw    50cm     | recovered from  -50.6 deg | bank after 4 s  32.7 | height lost   1.7 m | speed  5.4.. 8.3 m/s | peak rate   123 deg/s,  1.6 g | attitude error   2.8 deg | bands missed 0
rescue, right (the test)                 EasyStar | recovered from   50.6 deg | bank after 4 s  32.1 | height lost   0.7 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   2.4 deg | bands missed 0
  + 20 ms of pure delay                  EasyStar | recovered from   50.5 deg | bank after 4 s  32.2 | height lost   0.8 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   2.5 deg | bands missed 0
  + 40 ms of pure delay                  EasyStar | recovered from   50.3 deg | bank after 4 s  32.2 | height lost   0.8 m | speed  8.8..11.2 m/s | peak rate    86 deg/s,  1.6 g | attitude error   2.5 deg | bands missed 0
  surface rate limit 150 deg/s           EasyStar | recovered from   51.0 deg | bank after 4 s  32.2 | height lost   0.8 m | speed  8.8..11.2 m/s | peak rate    86 deg/s,  1.6 g | attitude error   2.6 deg | bands missed 0
  play 2 deg                             EasyStar | recovered from   50.1 deg | bank after 4 s  35.4 | height lost   0.7 m | speed  8.5..11.4 m/s | peak rate    80 deg/s,  1.5 g | attitude error   1.9 deg | bands missed 0
  tube reads +10 % of speed              EasyStar | recovered from   50.6 deg | bank after 4 s  32.3 | height lost   0.5 m | speed  8.0..11.2 m/s | peak rate    87 deg/s,  1.6 g | attitude error   2.1 deg | bands missed 0
  hand sways 2 deg/s before the throw    EasyStar | recovered from   50.6 deg | bank after 4 s  32.7 | height lost   0.9 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   2.4 deg | bands missed 0
rescue, left (the test)                  EasyStar | recovered from  -51.4 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  9.0..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  + 20 ms of pure delay                  EasyStar | recovered from  -51.1 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  8.9..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  + 40 ms of pure delay                  EasyStar | recovered from  -51.0 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  8.9..11.2 m/s | peak rate    85 deg/s,  1.7 g | attitude error   2.5 deg | bands missed 0
  surface rate limit 150 deg/s           EasyStar | recovered from  -50.3 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  8.9..11.2 m/s | peak rate    85 deg/s,  1.7 g | attitude error   2.6 deg | bands missed 0
  play 2 deg                             EasyStar | recovered from  -50.2 deg | bank after 4 s  35.5 | height lost   0.6 m | speed  8.7..11.4 m/s | peak rate    83 deg/s,  1.6 g | attitude error   1.7 deg | bands missed 0
  tube reads +10 % of speed              EasyStar | recovered from  -51.4 deg | bank after 4 s  32.4 | height lost   0.6 m | speed  7.8..11.2 m/s | peak rate    85 deg/s,  1.7 g | attitude error   2.1 deg | bands missed 0
  hand sways 2 deg/s before the throw    EasyStar | recovered from  -51.3 deg | bank after 4 s  32.1 | height lost   0.6 m | speed  8.9..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   3.4 deg | bands missed 0
```

### Frequency of the roll oscillation

Source: `probe_rollmode.cpp`.

```
./build2.sh probe_rollmode && ./probe_rollmode > out_rollmode.txt
```

`out_rollmode.txt`

```
50cm     wind 0, +  0 ms delay: roll rate sd    0.1 deg/s, zero crossings give 1.98 Hz, strongest line at 2.10 Hz, flew 60000 ms
50cm     wind 0, + 40 ms delay: roll rate sd    0.1 deg/s, zero crossings give 1.94 Hz, strongest line at 2.00 Hz, flew 60000 ms
50cm     wind 0, + 60 ms delay: roll rate sd    0.2 deg/s, zero crossings give 1.88 Hz, strongest line at 1.90 Hz, flew 60000 ms
50cm     wind 4, +  0 ms delay: roll rate sd   28.9 deg/s, zero crossings give 3.08 Hz, strongest line at 2.40 Hz, flew 60000 ms
50cm     wind 4, + 40 ms delay: roll rate sd   43.0 deg/s, zero crossings give 2.49 Hz, strongest line at 2.05 Hz, flew 60000 ms
50cm     wind 4, + 60 ms delay: roll rate sd  103.2 deg/s, zero crossings give 2.17 Hz, strongest line at 1.85 Hz, flew 60000 ms
EasyStar wind 0, +  0 ms delay: roll rate sd    0.0 deg/s, zero crossings give 0.41 Hz, strongest line at 0.25 Hz, flew 60000 ms
EasyStar wind 0, + 40 ms delay: roll rate sd    0.0 deg/s, zero crossings give 0.44 Hz, strongest line at 0.25 Hz, flew 60000 ms
EasyStar wind 0, + 60 ms delay: roll rate sd    0.0 deg/s, zero crossings give 0.42 Hz, strongest line at 0.25 Hz, flew 60000 ms
EasyStar wind 4, +  0 ms delay: roll rate sd    3.5 deg/s, zero crossings give 2.29 Hz, strongest line at 1.20 Hz, flew 60000 ms
EasyStar wind 4, + 40 ms delay: roll rate sd    3.9 deg/s, zero crossings give 2.44 Hz, strongest line at 1.20 Hz, flew 60000 ms
EasyStar wind 4, + 60 ms delay: roll rate sd    4.1 deg/s, zero crossings give 2.49 Hz, strongest line at 1.20 Hz, flew 60000 ms
```

### Fallback against the rudder and elevator that really stand there

Source: `probe_fallback.cpp`. The flight of `flight_test.cpp` (`radio_loss_glides_down_in_a_turn`). `out_fallback.txt` is the first run, without the count per wind; the numbers are the same.

```
./build2.sh probe_fallback && ./probe_fallback > out_fallback2.txt
```

`out_fallback2.txt`

```
Fallback after radio loss without a flight computer. 15 flights per line: wind 0, 2, 4 m/s; seeds 1-5. 20 microseconds are 1 degree.
what really stands at the tail               airframe | landed crashed | worst bank  top speed   mean sink  touch sink   circles
rudder -1.0 deg                              50cm     |  13/15    2/15 |     55 deg   11.2 m/s    0.96 m/s    5.85 m/s   0.9.. 2.9 | landed of 5 at wind 0, 2, 4: 5 5 3
rudder +0.0 deg                              50cm     |  13/15    2/15 |     61 deg   11.0 m/s    0.92 m/s    3.41 m/s   0.2.. 0.9 | landed of 5 at wind 0, 2, 4: 5 5 3
rudder +0.5 deg                              50cm     |  11/15    4/15 |     61 deg   11.8 m/s    0.93 m/s    5.35 m/s   0.3.. 1.8 | landed of 5 at wind 0, 2, 4: 5 5 1
rudder +1.0 deg                              50cm     |  13/15    2/15 |     56 deg   10.7 m/s    0.92 m/s    5.63 m/s   1.3.. 3.5 | landed of 5 at wind 0, 2, 4: 5 5 3
rudder +1.5 deg                              50cm     |  15/15    0/15 |     55 deg   10.0 m/s    0.95 m/s    1.80 m/s   1.7.. 3.9 | landed of 5 at wind 0, 2, 4: 5 5 5
rudder +2.0 deg                              50cm     |  14/15    1/15 |     55 deg    9.9 m/s    1.05 m/s    2.15 m/s   1.8.. 3.9 | landed of 5 at wind 0, 2, 4: 5 5 4
rudder +2.5 deg                              50cm     |  12/15    3/15 |     51 deg    9.9 m/s    1.22 m/s    3.14 m/s   2.0.. 4.3 | landed of 5 at wind 0, 2, 4: 5 5 2
rudder +3.0 deg                              50cm     |   1/15   14/15 |     52 deg   10.1 m/s    1.46 m/s    1.72 m/s   2.0.. 3.9 | landed of 5 at wind 0, 2, 4: 0 1 0
rudder +4.0 deg                              50cm     |   0/15   15/15 |     64 deg   12.3 m/s    2.31 m/s    4.20 m/s   1.5.. 2.7 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +5.0 deg                              50cm     |   0/15   15/15 |     74 deg   15.1 m/s    3.10 m/s    5.85 m/s   1.3.. 2.1 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +1.0 deg, elevator off by -2 deg      50cm     |  13/15    2/15 |     23 deg   11.0 m/s    1.29 m/s    3.65 m/s   0.6.. 1.0 | landed of 5 at wind 0, 2, 4: 5 5 3
rudder +1.0 deg, elevator off by -1 deg      50cm     |  12/15    3/15 |     42 deg    9.7 m/s    1.00 m/s    4.50 m/s   1.0.. 1.8 | landed of 5 at wind 0, 2, 4: 5 4 3
rudder +1.0 deg, elevator off by +1 deg      50cm     |  10/15    5/15 |     73 deg   11.1 m/s    1.02 m/s    4.84 m/s   0.9.. 4.6 | landed of 5 at wind 0, 2, 4: 5 4 1
rudder +1.0 deg, elevator off by +2 deg      50cm     |   1/15   14/15 |     74 deg   10.9 m/s    1.13 m/s    4.29 m/s   1.7.. 4.1 | landed of 5 at wind 0, 2, 4: 0 1 0
rudder -1.0 deg                              EasyStar |   8/15    7/15 |     64 deg   18.4 m/s    1.28 m/s    9.33 m/s   1.3.. 3.3 | landed of 5 at wind 0, 2, 4: 5 3 0
rudder +0.0 deg                              EasyStar |   5/15   10/15 |     63 deg   17.2 m/s    1.27 m/s   10.62 m/s   0.0.. 2.7 | landed of 5 at wind 0, 2, 4: 5 0 0
rudder +0.5 deg                              EasyStar |   9/15    6/15 |     58 deg   17.4 m/s    1.23 m/s    7.70 m/s   1.8.. 3.1 | landed of 5 at wind 0, 2, 4: 5 3 1
rudder +1.0 deg                              EasyStar |  13/15    2/15 |     58 deg   17.3 m/s    1.17 m/s    7.13 m/s   1.4.. 4.0 | landed of 5 at wind 0, 2, 4: 5 4 4
rudder +1.5 deg                              EasyStar |   8/15    7/15 |     58 deg   17.3 m/s    1.20 m/s    9.32 m/s   0.4.. 4.5 | landed of 5 at wind 0, 2, 4: 5 2 1
rudder +2.0 deg                              EasyStar |   9/15    6/15 |     58 deg   17.3 m/s    1.26 m/s    3.09 m/s   2.0.. 4.3 | landed of 5 at wind 0, 2, 4: 5 2 2
rudder +2.5 deg                              EasyStar |   0/15   15/15 |     59 deg   17.5 m/s    1.38 m/s    3.29 m/s   2.2.. 4.7 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +3.0 deg                              EasyStar |   0/15   15/15 |     59 deg   17.6 m/s    1.53 m/s    3.50 m/s   2.4.. 4.2 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +4.0 deg                              EasyStar |   0/15   15/15 |     60 deg   17.8 m/s    1.90 m/s    3.79 m/s   2.1.. 3.6 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +5.0 deg                              EasyStar |   0/15   15/15 |     61 deg   18.0 m/s    2.35 m/s    4.54 m/s   2.3.. 2.9 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +1.0 deg, elevator off by -2 deg      EasyStar |   0/15   15/15 |     16 deg   15.5 m/s    1.55 m/s    2.31 m/s   0.5.. 1.0 | landed of 5 at wind 0, 2, 4: 0 0 0
rudder +1.0 deg, elevator off by -1 deg      EasyStar |  11/15    4/15 |     55 deg   18.4 m/s    1.21 m/s    2.80 m/s   0.7.. 2.3 | landed of 5 at wind 0, 2, 4: 5 5 1
rudder +1.0 deg, elevator off by +1 deg      EasyStar |   3/15   12/15 |     77 deg   17.1 m/s    1.49 m/s    6.31 m/s   2.8.. 5.1 | landed of 5 at wind 0, 2, 4: 0 1 2
rudder +1.0 deg, elevator off by +2 deg      EasyStar |   0/15   15/15 |     76 deg   15.9 m/s    1.54 m/s   10.11 m/s   0.4.. 5.4 | landed of 5 at wind 0, 2, 4: 0 0 0
```

### Surfaces that stand off by a fixed angle, under the autopilot

Source: `probe_trim.cpp`. The line for 3 degrees of aileron is not a result: the scripted hand climb of the harness uses no aileron and does not reach 30 m.

```
./build3.sh probe_trim && ./probe_trim 1 > out_trim1.txt && ./probe_trim 2 > out_trim2.txt
```

`out_trim1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
rudder stands +1 deg off           50cm      0/15 |   2.15   0.88 |    5.4    2.5 |  1.25  1.26 |  2.24  1.81 | 0.831 1.064 |  -1.87   2.12   9.41 |   6.65   0.44 | 0: 
      level: bank mean -0.41..0.65 deg, speed mean 1.064, lowest 0.831, throttle 0.34 | circle: bank -7.4..8.2 off target, lowest speed 0.811
rudder stands +2 deg off           50cm      0/15 |   1.95   0.84 |    5.0    3.1 |  1.26  1.25 |  2.14  1.76 | 0.826 1.065 |  -1.79   2.25  10.22 |   6.38   0.43 | 0: 
      level: bank mean 0.17..3.11 deg, speed mean 1.065, lowest 0.826, throttle 0.34 | circle: bank -7.2..8.0 off target, lowest speed 0.811
rudder stands +3 deg off           50cm     10/15 |   1.35   0.79 |    4.9    2.8 |  1.26  1.18 |  2.30  2.02 | 0.822 1.066 |  -1.78   2.27  14.09 |   6.71   0.43 | 10: level-bank-right=5.11[-5,5] level-bank-right=9.41[-5,9] level-bank-right=9.38[-5,9] level-bank-right=9.49[-5,9] level-bank-right=9.53[-5,9] level-bank-right=13.67[-5,13] level-bank-right=14.09[-5,13] level-bank-right=13.87[-5,13] level-bank-right=13.72[-5,13] level-bank-right=13.75[-5,13] 
      level: bank mean 4.42..7.51 deg, speed mean 1.066, lowest 0.822, throttle 0.34 | circle: bank -4.8..13.3 off target, lowest speed 0.847
elevator stands +2 deg off         50cm      0/15 |   1.90   0.82 |    4.7    2.3 |  1.25  1.28 |  2.29  1.86 | 0.857 1.061 |  -1.73   2.15   9.37 |   7.07   0.49 | 0: 
      level: bank mean -0.34..1.00 deg, speed mean 1.061, lowest 0.857, throttle 0.34 | circle: bank -6.7..7.9 off target, lowest speed 0.800
elevator stands -2 deg off         50cm      0/15 |   2.50   0.77 |    5.5    2.3 |  1.25  1.28 |  2.29  2.00 | 0.832 1.065 |  -2.01   2.25   9.43 |   5.93   0.35 | 0: 
      level: bank mean -0.24..0.69 deg, speed mean 1.065, lowest 0.832, throttle 0.34 | circle: bank -7.4..7.3 off target, lowest speed 0.824
```

`out_trim2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
aileron stands +1 deg off          EasyStar  0/15 |   1.43   0.99 |    4.3    2.7 |  1.00  1.28 |  2.36  2.46 | 0.863 1.051 |  -1.76   2.59   2.54 |   3.48   0.51 | 0: 
      level: bank mean -0.69..0.20 deg, speed mean 1.051, lowest 0.863, throttle 0.16 | circle: bank -2.5..2.9 off target, lowest speed 0.891
aileron stands +2 deg off          EasyStar 12/15 |   2.16   0.89 |    4.2    3.2 |  1.01  1.39 |  1.98  2.43 | 0.869 1.062 |  -1.64   2.26  17.22 |   3.48   0.51 | 24: level-bank-left=-12.28[-5,5] level-bank-right=-12.03[-5,5] level-bank-left=-12.01[-5,5] level-bank-right=-11.52[-5,5] level-bank-left=-12.60[-5,5] level-bank-right=-12.11[-5,5] level-bank-left=-12.40[-5,5] level-bank-right=-11.97[-5,5] level-bank-left=-12.94[-5,5] level-bank-right=-12.33[-5,5] level-bank-left=-11.47[-9,5] level-
      level: bank mean -14.97..-0.34 deg, speed mean 1.062, lowest 0.869, throttle 0.17 | circle: bank -2.5..4.9 off target, lowest speed 0.878
aileron stands +3 deg off          EasyStar 15/15 | -1000000000.00 -1000000000.00 | 1000000000.0 1000000000.0 | 1000000000.00 1000000000.00 | -1000000000.00 -1000000000.00 | 119047624.454 0.000 | 999999990.00 -1000000000.00 -1000000000.00 |   0.00   0.00 | 285: autopilot-flies=0.00[1,1] still-flying=0.00[1,1] level-h-low=999999990.00[-2.5,2.5] level-h-high=-1000000010.00[-2.5,2.5] level-v-low=119047624.45[0.85,1.1] level-v-high=-119047624.45[0.9,1.15] level-bank-left=1000000000.00[-5,5] level-bank-right=-1000000000.00[-5,5] est-attitude=-1000000000.00[0,4] est-speed=1000000000.00[0,0.9
      level: bank mean 0.00..0.00 deg, speed mean 0.000, lowest 119047624.454, throttle 0.00 | circle: bank 999999970.0..-1000000000.0 off target, lowest speed 119047624.454
rudder stands +2 deg off           EasyStar  0/15 |   1.48   0.86 |    4.6    2.4 |  1.01  1.38 |  2.58  1.92 | 0.862 1.050 |  -1.71   2.56   2.80 |   3.50   0.51 | 0: 
      level: bank mean -0.71..0.51 deg, speed mean 1.050, lowest 0.862, throttle 0.16 | circle: bank -2.9..2.7 off target, lowest speed 0.885
elevator stands +2 deg off         EasyStar  0/15 |   1.60   1.02 |    5.7    2.6 |  1.01  1.46 |  2.33  1.80 | 0.868 1.051 |  -1.71   2.54   3.45 |   3.60   0.55 | 0: 
      level: bank mean -0.68..0.89 deg, speed mean 1.051, lowest 0.868, throttle 0.16 | circle: bank -2.8..2.6 off target, lowest speed 0.894
elevator stands -2 deg off         EasyStar  0/15 |   1.32   1.00 |    4.4    2.8 |  1.00  1.28 |  2.43  2.70 | 0.860 1.051 |  -1.72   2.56   3.02 |   3.11   0.46 | 0: 
      level: bank mean -0.65..0.99 deg, speed mean 1.051, lowest 0.860, throttle 0.16 | circle: bank -2.8..3.1 off target, lowest speed 0.898
```

### GNSS

Source: `probe_gnss.cpp`. Part 1: delay. Part 2: receiver filter and noise. Part 3: faults on the test's flight, level and in the circle. In the circle the bank band of the level test (15 degrees) is missed by construction.

```
./build.sh probe_gnss && for p in 1 2 3; do ./probe_gnss $p > out_gnss$p.txt; done
```

`out_gnss1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
fix arrives 120 ms late            50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
fix arrives 20 ms late             50cm      0/15 |   1.36   0.87 |    6.5    3.4 |  1.25  1.30 |  2.43  2.12 | 0.841 1.065 |  -1.85   2.19   6.99 |   6.44   0.44 | 0: 
fix arrives 220 ms late            50cm      0/15 |   3.50   0.96 |    7.7    3.4 |  1.26  1.28 |  2.19  1.86 | 0.785 1.062 |  -1.94   2.23   8.45 |   6.45   0.41 | 0: 
fix arrives 320 ms late            50cm      0/15 |   4.31   1.43 |    9.4    5.3 |  1.26  1.24 |  2.42  2.26 | 0.762 1.061 |  -1.92   2.09   7.69 |   6.47   0.41 | 0: 
fix arrives 520 ms late            50cm      1/15 |   6.46   2.30 |   10.0   11.3 |  1.29  1.16 |  2.76  2.66 | 0.766 1.059 |  -1.82   2.22   8.38 |   6.45   0.41 | 1: est-attitude=6.46[0,6] 
fix arrives 120 ms late            EasyStar  0/15 |   1.45   0.96 |    5.4    2.6 |  1.01  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
fix arrives 20 ms late             EasyStar  0/15 |   1.94   1.00 |    6.6    3.5 |  0.99  1.52 |  2.52  2.13 | 0.869 1.051 |  -1.70   2.56   3.48 |   3.35   0.51 | 0: 
fix arrives 220 ms late            EasyStar  0/15 |   2.52   1.12 |    5.7    2.8 |  1.02  1.27 |  2.49  2.19 | 0.859 1.049 |  -1.79   2.59   2.97 |   3.48   0.49 | 0: 
fix arrives 320 ms late            EasyStar  0/15 |   3.39   1.30 |    6.1    3.6 |  1.03  1.23 |  2.47  2.45 | 0.852 1.049 |  -1.80   2.59   3.04 |   3.46   0.47 | 0: 
fix arrives 520 ms late            EasyStar  0/15 |   4.46   1.61 |    7.2    6.1 |  1.05  1.32 |  2.44  2.90 | 0.834 1.048 |  -1.79   2.56   3.00 |   3.33   0.42 | 0: 
```

`out_gnss2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
receiver smooths velocity, 0.2 s   50cm      0/15 |   3.74   1.13 |    7.6    3.9 |  1.26  1.30 |  2.20  2.16 | 0.774 1.062 |  -1.86   2.21   7.89 |   6.41   0.41 | 0: 
receiver smooths velocity, 0.5 s   50cm      0/15 |   4.60   2.05 |    8.9    9.1 |  1.28  1.31 |  2.29  2.76 | 0.791 1.061 |  -1.74   2.13   8.67 |   6.20   0.41 | 0: 
receiver smooths velocity, 1.0 s   50cm      1/15 |   6.07   3.26 |   11.5   11.3 |  1.34  1.55 |  2.38  4.09 | 0.803 1.062 |  -2.14   2.06   9.17 |   5.76   0.38 | 1: est-attitude=6.07[0,6] 
all GNSS errors times 3            50cm      3/15 |   2.18   0.90 |    5.5    2.4 |  1.31  1.27 |  2.46  1.81 | 0.834 1.064 |  -1.82   2.20   9.55 |   6.68   0.45 | 3: est-position=7.02[0,7] est-position=7.02[0,7] est-position=7.03[0,7] 
all GNSS errors times 6            50cm     15/15 |   2.78   1.12 |    6.9    3.6 |  1.39  1.26 |  2.59  2.13 | 0.840 1.066 |  -1.77   2.22   8.31 |   6.76   0.45 | 15: est-position=11.43[0,7] est-position=14.03[0,7] est-position=13.10[0,7] est-position=11.44[0,7] est-position=7.34[0,7] est-position=11.42[0,7] est-position=14.03[0,7] est-position=13.07[0,7] est-position=11.21[0,7] est-position=7.34[0,7] est-position=11.44[0,7] est-position=14.08[0,7] est-position=13.06[0,7] est-position=10.99[0
receiver smooths velocity, 0.2 s   EasyStar  0/15 |   2.92   1.14 |    6.3    3.0 |  1.02  1.24 |  2.38  2.33 | 0.857 1.049 |  -1.74   2.59   2.89 |   3.41   0.48 | 0: 
receiver smooths velocity, 0.5 s   EasyStar  0/15 |   3.36   1.36 |    7.6    5.9 |  1.04  1.29 |  2.44  2.96 | 0.832 1.048 |  -1.70   2.57   3.09 |   3.17   0.42 | 0: 
receiver smooths velocity, 1.0 s   EasyStar  0/15 |   3.57   2.96 |    8.7    9.6 |  1.07  1.44 |  2.43  3.92 | 0.811 1.048 |  -2.10   2.34   3.66 |   3.06   0.41 | 0: 
all GNSS errors times 3            EasyStar  3/15 |   1.68   1.03 |    5.5    2.7 |  1.02  1.40 |  2.67  1.97 | 0.866 1.051 |  -1.75   2.51   3.29 |   3.52   0.51 | 3: est-position=7.02[0,7] est-position=7.02[0,7] est-position=7.04[0,7] 
all GNSS errors times 6            EasyStar 15/15 |   2.24   1.23 |    6.5    2.7 |  1.06  1.39 |  2.77  1.96 | 0.864 1.052 |  -1.73   2.42   3.61 |   3.56   0.51 | 15: est-position=11.43[0,7] est-position=14.03[0,7] est-position=12.86[0,7] est-position=10.01[0,7] est-position=9.32[0,7] est-position=11.42[0,7] est-position=14.05[0,7] est-position=12.82[0,7] est-position=10.00[0,7] est-position=9.32[0,7] est-position=11.44[0,7] est-position=14.09[0,7] est-position=12.67[0,7] est-position=9.98[0,
```

`out_gnss3.txt`

```

Faults in level flight. Seed 11, wind 2 m/s, watched for 60 s.
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
none                                     50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.4  0.96 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: silent                50cm     | autopilot fly   |  0.88  1.15  1.04 |   -1.5    0.4 |   1.8   3.0  1.77 |   1.0  -1.0 | 2.0/-1.0/-1.0/-1.0     | 0: 
repeats its last fix                     50cm     | autopilot fly   |  0.85  1.31  1.11 |   -1.5    0.5 |   4.8   7.0 11.20 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
silent 3 s in every 10 s                 50cm     | autopilot fly   |  0.89  1.14  1.06 |   -1.5    0.4 |   1.1   2.5  1.11 |   1.0  -1.0 | 2.0/-1.0/-1.0/-1.0     | 0: 
position jumps 10 m for 10 s             50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.6  0.99 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
position jumps 30 m for 10 s             50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.4  0.96 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
velocity off by 1 m/s N and E, 10 s      50cm     | autopilot fly   |  0.88  1.19  1.06 |   -1.3    0.4 |   2.5   4.7  1.78 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
velocity off by 3 m/s N and E, 10 s      50cm     | autopilot fly   |  0.89  1.19  1.07 |   -1.2    0.5 |   3.1   4.9  4.75 |   1.0  -1.0 | 2.1/-1.0/-1.0/-1.0     | 0: 
position creeps 1 m/s                    50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.6  0.95 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
height creeps up 0.5 m/s                 50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.4  0.96 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
none                                     EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.96 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: silent                EasyStar | autopilot fly   |  0.89  1.15  1.05 |   -1.5    0.7 |   1.8   2.3  1.86 |   0.7  -1.0 | 2.0/-1.0/-1.0/-1.0     | 0: 
repeats its last fix                     EasyStar | autopilot fly   |  0.86  1.27  1.09 |   -2.1    0.8 |   4.4   5.3  9.36 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
silent 3 s in every 10 s                 EasyStar | autopilot fly   |  0.89  1.14  1.05 |   -1.5    0.6 |   1.3   1.4  1.26 |   0.7  -1.0 | 2.0/-1.0/-1.0/-1.0     | 0: 
position jumps 10 m for 10 s             EasyStar | autopilot fly   |  0.89  1.11  1.05 |   -1.4    0.6 |   0.7   1.4  0.95 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
position jumps 30 m for 10 s             EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.96 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
velocity off by 1 m/s N and E, 10 s      EasyStar | autopilot fly   |  0.90  1.14  1.05 |   -1.4    0.5 |   2.3   2.9  1.35 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
velocity off by 3 m/s N and E, 10 s      EasyStar | autopilot fly   |  0.89  1.12  1.05 |   -1.4    0.6 |   1.0   1.1  1.38 |   0.7  -1.0 | 2.1/-1.0/-1.0/-1.0     | 0: 
position creeps 1 m/s                    EasyStar | autopilot fly   |  0.90  1.12  1.04 |   -1.4    0.5 |   1.0   1.4  0.91 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
height creeps up 0.5 m/s                 EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.5 |   0.6   1.3  0.96 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 

Faults in the 20 degree circle. Seed 11, wind 2 m/s, watched for 60 s.
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
none                                     50cm     | autopilot fly   |  0.94  1.20  1.10 |   -1.3    0.6 |   0.5  25.0  1.14 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.98[0,15] 
simulator's fault: silent                50cm     | autopilot fly   |  0.93  1.19  1.09 |   -1.3    0.6 |   1.0  24.8  1.58 |   1.1  -1.0 | 2.0/-1.0/-1.0/-1.0     | 1: bank=24.79[0,15] 
repeats its last fix                     50cm     | autopilot fly   |  0.94  1.30  1.14 |   -1.2    0.9 |   2.3  24.9  6.05 |   1.0  -1.0 | 2.4/-1.0/-1.0/-1.0     | 1: bank=24.94[0,15] 
silent 3 s in every 10 s                 50cm     | autopilot fly   |  0.93  1.20  1.09 |   -1.3    0.6 |   1.0  24.8  1.20 |   1.1  -1.0 | 2.0/-1.0/-1.0/-1.0     | 1: bank=24.79[0,15] 
position jumps 10 m for 10 s             50cm     | autopilot fly   |  0.94  1.20  1.10 |   -1.3    0.6 |   0.5  25.0  1.17 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=25.01[0,15] 
position jumps 30 m for 10 s             50cm     | autopilot fly   |  0.94  1.20  1.10 |   -1.3    0.6 |   0.5  25.0  1.14 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.98[0,15] 
velocity off by 1 m/s N and E, 10 s      50cm     | autopilot fly   |  0.95  1.20  1.09 |   -1.3    0.6 |   1.4  25.0  2.03 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.96[0,15] 
velocity off by 3 m/s N and E, 10 s      50cm     | autopilot fly   |  0.94  1.20  1.09 |   -1.3    0.6 |   0.5  24.8  1.17 |   1.1  -1.0 | 2.1/-1.0/-1.0/-1.0     | 1: bank=24.83[0,15] 
position creeps 1 m/s                    50cm     | autopilot fly   |  0.94  1.20  1.09 |   -1.3    0.6 |   0.6  25.0  1.14 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.98[0,15] 
height creeps up 0.5 m/s                 50cm     | autopilot fly   |  0.94  1.20  1.10 |   -1.4    0.6 |   0.5  25.0  1.14 |   1.2  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.98[0,15] 
none                                     EasyStar | autopilot fly   |  0.94  1.17  1.08 |   -1.3    0.4 |   0.5  22.6  1.09 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.58[0,15] 
simulator's fault: silent                EasyStar | autopilot fly   |  0.93  1.16  1.07 |   -1.2    0.4 |   1.1  22.9  1.72 |   0.9  -1.0 | 2.0/-1.0/-1.0/-1.0     | 1: bank=22.94[0,15] 
repeats its last fix                     EasyStar | autopilot fly   |  0.96  1.26  1.13 |   -1.6    0.5 |   2.7  23.4  7.49 |   1.0  -1.0 | 2.5/-1.0/-1.0/-1.0     | 1: bank=23.41[0,15] 
silent 3 s in every 10 s                 EasyStar | autopilot fly   |  0.94  1.17  1.08 |   -1.3    0.4 |   1.0  22.6  1.17 |   0.9  -1.0 | 2.0/-1.0/-1.0/-1.0     | 1: bank=22.55[0,15] 
position jumps 10 m for 10 s             EasyStar | autopilot fly   |  0.94  1.17  1.08 |   -1.3    0.3 |   0.6  22.6  1.18 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.59[0,15] 
position jumps 30 m for 10 s             EasyStar | autopilot fly   |  0.94  1.17  1.08 |   -1.3    0.4 |   0.5  22.6  1.07 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.58[0,15] 
velocity off by 1 m/s N and E, 10 s      EasyStar | autopilot fly   |  0.93  1.17  1.08 |   -1.3    0.4 |   1.4  22.6  2.12 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.61[0,15] 
velocity off by 3 m/s N and E, 10 s      EasyStar | autopilot fly   |  0.93  1.19  1.08 |   -1.2    0.6 |   2.0  23.2  4.36 |   0.9  -1.0 | 2.1/-1.0/-1.0/-1.0     | 1: bank=23.24[0,15] 
position creeps 1 m/s                    EasyStar | autopilot fly   |  0.93  1.16  1.08 |   -1.2    0.4 |   0.8  22.6  1.14 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.60[0,15] 
height creeps up 0.5 m/s                 EasyStar | autopilot fly   |  0.94  1.17  1.08 |   -1.3    0.3 |   0.5  22.6  1.09 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=22.57[0,15] 
```

### Barometer

Source: `probe_baro.cpp`. Part 1: static error with airspeed. Part 2: with throttle, and noise. Part 3: faults.

```
./build.sh probe_baro && for p in 1 2 3; do ./probe_baro $p > out_baro$p.txt; done
```

`out_baro1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
static error -0.5 of dynamic pressure 50cm      0/15 |   1.63   0.79 |    4.9    2.3 |  2.26  1.29 |  2.19  1.77 | 0.834 1.064 |  -3.08   1.14   9.12 |   6.46   0.42 | 0: 
static error -0.2 of dynamic pressure 50cm      0/15 |   1.84   0.85 |    4.9    2.3 |  1.29  1.28 |  2.23  1.89 | 0.834 1.064 |  -2.38   1.82   9.45 |   6.49   0.43 | 0: 
static error +0.2 of dynamic pressure 50cm      0/15 |   2.62   0.91 |    5.2    2.7 |  1.72  1.31 |  2.32  1.95 | 0.843 1.064 |  -1.45   2.67   9.81 |   6.49   0.43 | 0: 
static error +0.5 of dynamic pressure 50cm      0/15 |   3.15   0.93 |    5.7    3.2 |  2.51  1.32 |  2.37  1.91 | 0.846 1.063 |  -0.76   3.27  10.03 |   6.49   0.44 | 0: 
static error +1.0 of dynamic pressure 50cm     14/15 |   3.78   1.03 |    6.3    3.8 |  4.07  1.32 |  2.39  1.82 | 0.827 1.063 |   0.35   4.21  10.22 |   6.47   0.45 | 19: level-h-high=2.62[-2.5,2.5] est-height=2.67[0,2.5] circle-h-high=3.44[-3,3] level-h-high=2.53[-2.5,2.5] est-height=2.59[0,2.5] level-h-high=2.73[-2.5,2.5] est-height=2.81[0,2.5] level-h-high=2.71[-2.5,2.5] est-height=2.73[0,2.5] est-height=3.05[0,2.5] est-height=2.93[0,2.5] est-height=3.12[0,2.5] est-height=3.19[0,2.5] est-heigh
static error -0.5 of dynamic pressure EasyStar  1/15 |   2.32   0.83 |    5.6    2.8 |  3.09  1.45 |  2.30  1.92 | 0.892 1.053 |  -3.82   0.42   3.39 |   3.47   0.49 | 1: est-height=2.77[0,2.5] 
static error -0.2 of dynamic pressure EasyStar  0/15 |   1.60   0.96 |    5.5    2.7 |  1.61  1.40 |  2.40  2.00 | 0.874 1.051 |  -2.57   1.73   3.16 |   3.48   0.50 | 0: 
static error +0.2 of dynamic pressure EasyStar  0/15 |   1.76   0.99 |    5.6    2.5 |  1.87  1.36 |  2.56  2.08 | 0.850 1.050 |  -0.93   3.39   3.09 |   3.38   0.50 | 0: 
static error +0.5 of dynamic pressure EasyStar  9/15 |   2.51   1.07 |    6.1    2.9 |  3.48  1.38 |  2.62  2.19 | 0.835 1.051 |   0.27   4.52   3.25 |   3.19   0.48 | 9: est-height=2.52[0,2.5] est-height=2.60[0,2.5] est-height=2.68[0,2.5] est-height=2.61[0,2.5] est-height=2.85[0,2.5] est-height=2.79[0,2.5] est-height=3.05[0,2.5] est-height=2.96[0,2.5] est-height=2.76[0,2.5] 
static error +1.0 of dynamic pressure EasyStar 15/15 |   4.38   1.40 |   11.7    3.7 |  6.86  1.49 |  2.78  1.93 | 0.804 1.058 |   2.46   6.90   3.30 |   3.64   0.59 | 71: level-h-low=3.68[-2.5,2.5] level-h-high=4.04[-2.5,2.5] est-height=4.20[0,2.5] circle-h-low=3.79[-3,3] circle-h-high=4.78[-3,3] level-h-low=3.35[-2.5,2.5] level-h-high=4.06[-2.5,2.5] est-height=4.16[0,2.5] circle-h-low=3.30[-3,3] circle-h-high=4.01[-3,3] level-h-low=3.86[-2.5,2.5] level-h-high=4.45[-2.5,2.5] est-height=4.60[0,2.5
```

`out_baro2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
-30 Pa at full throttle            50cm      0/15 |   4.09   0.97 |    8.1    3.2 |  2.10  1.30 |  2.55  1.86 | 0.845 1.064 |  -3.14   1.26  10.10 |   6.45   0.43 | 0: 
-10 Pa at full throttle            50cm      0/15 |   2.83   0.92 |    5.7    2.3 |  1.04  1.30 |  2.36  1.92 | 0.842 1.064 |  -2.24   1.91   9.82 |   6.45   0.43 | 0: 
+10 Pa at full throttle            50cm      0/15 |   1.66   0.84 |    5.0    2.7 |  1.64  1.29 |  2.19  1.96 | 0.831 1.064 |  -1.54   2.58   9.43 |   6.63   0.44 | 0: 
+30 Pa at full throttle            50cm      0/15 |   4.24   0.95 |    9.6    3.7 |  2.90  1.28 |  2.65  1.99 | 0.812 1.063 |  -0.52   3.27   8.91 |   7.20   0.49 | 0: 
6 Pa more white noise              50cm      0/15 |   2.12   0.90 |    4.9    2.4 |  1.31  1.30 |  2.28  1.93 | 0.836 1.064 |  -1.90   2.21   9.60 |   6.57   0.43 | 0: 
-30 Pa at full throttle            EasyStar  0/15 |   4.43   1.09 |    9.5    5.1 |  1.36  1.44 |  2.83  1.80 | 0.870 1.051 |  -2.31   2.02   3.12 |   3.43   0.51 | 0: 
-10 Pa at full throttle            EasyStar  0/15 |   2.42   0.98 |    5.4    2.5 |  0.89  1.40 |  2.54  1.89 | 0.866 1.051 |  -1.93   2.40   3.09 |   3.43   0.50 | 0: 
+10 Pa at full throttle            EasyStar  0/15 |   2.16   0.93 |    5.7    3.0 |  1.18  1.34 |  2.53  2.23 | 0.860 1.050 |  -1.56   2.75   3.08 |   3.47   0.51 | 0: 
+30 Pa at full throttle            EasyStar  2/15 |   4.71   1.08 |    8.6    5.4 |  1.65  1.30 |  2.84  2.57 | 0.855 1.049 |  -1.23   3.08   3.13 |   3.57   0.52 | 2: est-attitude=4.19[0,4] est-attitude=4.05[0,4] 
6 Pa more white noise              EasyStar  0/15 |   1.54   0.95 |    5.7    2.7 |  1.02  1.35 |  2.50  2.16 | 0.857 1.050 |  -1.79   2.47   3.01 |   3.46   0.51 | 0: 
```

`out_baro3.txt`

```

Faults in level flight. Seed 11, wind 2 m/s, watched for 60 s (180 s where said).
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
none                                     50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.4  0.96 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: silent                50cm     | autopilot fly   |  0.91  1.17  1.06 |   -3.4    0.4 |   0.7   2.5  0.97 |   2.5  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
repeats its last reading                 50cm     | autopilot fly   |  0.94  1.12  1.06 |   -0.3   14.2 |   0.8   2.5  0.98 |  14.4  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=14.56[0,9] 
repeats its last reading, 180 s          50cm     | autopilot fly   |  0.94  1.15  1.07 |   -0.3   75.6 |   1.3   3.0  1.07 |  75.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=75.88[0,9] 
drifts +0.03 Pa/s (-0.15 m/min)          50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.4    0.4 |   0.7   2.4  0.96 |   0.8  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.03 Pa/s, 180 s                 50cm     | autopilot fly   |  0.91  1.16  1.06 |   -1.4    0.4 |   1.1   3.6  1.02 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.50 Pa/s (-2.50 m/min)          50cm     | autopilot fly   |  0.91  1.14  1.06 |   -0.3    1.6 |   0.7   2.4  0.96 |   1.5  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.50 Pa/s, 180 s                 50cm     | autopilot fly   |  0.91  1.16  1.06 |   -0.3    6.4 |   1.1   3.5  1.02 |   6.4  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts -0.50 Pa/s (+2.50 m/min)          50cm     | autopilot fly   |  0.90  1.14  1.06 |   -3.7    0.4 |   0.7   2.5  0.96 |   3.5  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts -0.50 Pa/s, 180 s                 50cm     | autopilot fly   |  0.90  1.16  1.06 |   -8.7    0.4 |   1.1   3.6  1.02 |   8.5  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=9.10[0,9] 
drifts +2.00 Pa/s (-9.98 m/min)          50cm     | autopilot fly   |  0.91  1.14  1.06 |   -0.3    8.7 |   0.7   2.3  0.97 |   8.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=9.02[0,9] 
drifts -2.00 Pa/s (+9.98 m/min)          50cm     | autopilot fly   |  0.89  1.14  1.06 |  -10.9    0.3 |   0.7   2.6  0.97 |  10.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=11.27[0,9] 
jumps +30 Pa (-2.5 m)                    50cm     | autopilot fly   |  0.91  1.20  1.06 |   -0.3    3.0 |   0.9   2.7  1.01 |   2.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
jumps -30 Pa (+2.5 m)                    50cm     | autopilot fly   |  0.84  1.17  1.06 |   -4.0   -0.1 |   1.6   2.8  0.92 |   3.5  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
jumps +100 Pa (-8.3 m)                   50cm     | autopilot fly   |  0.91  1.17  1.06 |   -3.4    0.4 |   0.7   2.5  0.97 |   2.5  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
jumps -100 Pa (+8.3 m)                   50cm     | autopilot fly   |  0.91  1.17  1.06 |   -3.4    0.4 |   0.7   2.5  0.97 |   2.5  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
none                                     EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.96 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
simulator's fault: silent                EasyStar | autopilot fly   |  0.90  1.13  1.05 |   -3.8    0.4 |   0.6   1.4  0.96 |   2.7  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
repeats its last reading                 EasyStar | autopilot fly   |  0.93  1.10  1.04 |  -12.4    0.3 |   0.5   1.4  0.97 |  12.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=12.73[0,9] 
repeats its last reading, 180 s          EasyStar | autopilot land  |  0.00  1.10  1.04 |  -30.0    0.3 |   0.5   1.4  0.98 |  30.3  -1.0 | -1.0/-1.0/-1.0/-1.0    | 3: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] h-range=30.35[0,9] 
drifts +0.03 Pa/s (-0.15 m/min)          EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.3    0.6 |   0.6   1.3  0.96 |   0.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.03 Pa/s, 180 s                 EasyStar | autopilot fly   |  0.90  1.13  1.05 |   -1.4    0.6 |   0.7   1.7  1.09 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.50 Pa/s (-2.50 m/min)          EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -0.4    2.2 |   0.6   1.3  0.96 |   1.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +0.50 Pa/s, 180 s                 EasyStar | autopilot fly   |  0.90  1.13  1.05 |   -0.4    6.6 |   0.7   1.7  1.09 |   6.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts -0.50 Pa/s (+2.50 m/min)          EasyStar | autopilot fly   |  0.90  1.11  1.04 |   -3.2    0.3 |   0.6   1.4  0.96 |   3.2  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts -0.50 Pa/s, 180 s                 EasyStar | autopilot fly   |  0.90  1.13  1.04 |   -8.5    0.3 |   0.7   1.7  1.10 |   8.4  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
drifts +2.00 Pa/s (-9.98 m/min)          EasyStar | autopilot fly   |  0.89  1.13  1.05 |    0.1    9.5 |   0.7   1.3  0.96 |   9.2  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=9.43[0,9] 
drifts -2.00 Pa/s (+9.98 m/min)          EasyStar | autopilot fly   |  0.90  1.11  1.04 |  -10.1    0.3 |   0.6   1.4  0.96 |  10.6  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: h-range=10.45[0,9] 
jumps +30 Pa (-2.5 m)                    EasyStar | autopilot fly   |  0.90  1.14  1.05 |    0.2    3.2 |   1.1   1.5  0.94 |   2.8  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
jumps -30 Pa (+2.5 m)                    EasyStar | autopilot fly   |  0.89  1.11  1.05 |   -3.8    0.3 |   1.0   1.2  0.97 |   3.2  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
jumps +100 Pa (-8.3 m)                   EasyStar | autopilot fly   |  0.90  1.13  1.05 |   -3.8    0.4 |   0.6   1.4  0.96 |   2.7  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
jumps -100 Pa (+8.3 m)                   EasyStar | autopilot fly   |  0.90  1.13  1.05 |   -3.8    0.4 |   0.6   1.4  0.96 |   2.7  -1.0 | -1.0/2.0/-1.0/-1.0     | 0: 
```

### Inertial sensor

Source: `probe_imu.cpp`. Part 1: lever arm and mounting. Part 2: scale, drift, lost samples. Part 3: vibration. Part 4: faults and the rescue. The line with a 4 g range shows 1e9 where a flight ended early.

```
./build.sh probe_imu && for p in 1 2 3 4; do ./probe_imu $p > out_imu$p.txt; done
```

`out_imu1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
sensor 5 cm ahead, 1 cm below      50cm      0/15 |   2.11   0.88 |    5.0    2.4 |  1.25  1.29 |  2.24  1.94 | 0.838 1.064 |  -1.88   2.25   9.61 |   6.48   0.43 | 0: 
three times that arm               50cm      0/15 |   1.85   0.87 |    5.0    2.5 |  1.25  1.28 |  2.15  1.94 | 0.839 1.064 |  -1.81   2.24   9.50 |   6.42   0.43 | 0: 
mounted 2 deg rolled               50cm      0/15 |   2.66   2.82 |    9.3    3.4 |  1.25  1.25 |  2.19  1.86 | 0.819 1.066 |  -1.88   2.08   8.58 |   6.37   0.43 | 0: 
mounted 3 deg pitched              50cm      0/15 |   3.37   3.39 |    8.2    3.9 |  1.25  1.25 |  2.51  1.94 | 0.837 1.064 |  -1.86   2.16  10.46 |   6.49   0.43 | 0: 
mounted 5 deg yawed                50cm      0/15 |   2.57   2.58 |    4.9    3.3 |  1.26  1.25 |  2.44  1.89 | 0.864 1.064 |  -2.01   2.13   8.16 |   6.33   0.41 | 0: 
sensor 15 cm ahead, 3 cm below     EasyStar  0/15 |   1.27   0.95 |    5.6    2.6 |  1.00  1.38 |  2.49  2.08 | 0.864 1.050 |  -1.73   2.57   3.10 |   3.42   0.50 | 0: 
three times that arm               EasyStar  0/15 |   1.54   0.93 |    5.9    2.6 |  0.99  1.41 |  2.48  2.09 | 0.865 1.051 |  -1.74   2.56   3.16 |   3.36   0.49 | 0: 
mounted 2 deg rolled               EasyStar  0/15 |   2.73   2.72 |    6.4    3.9 |  1.00  1.33 |  2.46  2.41 | 0.879 1.055 |  -1.60   2.06   4.03 |   3.47   0.49 | 0: 
mounted 3 deg pitched              EasyStar  0/15 |   3.85   3.58 |    8.9    4.8 |  1.01  1.47 |  2.63  2.17 | 0.867 1.050 |  -1.74   2.48   3.38 |   3.42   0.51 | 0: 
mounted 5 deg yawed                EasyStar  0/15 |   1.45   2.44 |    6.0    3.8 |  0.99  1.28 |  2.65  2.56 | 0.863 1.051 |  -1.72   2.53   3.24 |   3.40   0.50 | 0: 
```

`out_imu2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
gyro and accel scale +2 %          50cm      0/15 |   2.26   1.00 |    4.9    4.6 |  1.25  1.29 |  2.23  1.89 | 0.841 1.063 |  -1.91   2.22   9.67 |   6.41   0.43 | 0: 
gyro scale -2 %                    50cm      0/15 |   2.38   0.85 |    5.2    4.9 |  1.25  1.25 |  2.33  2.14 | 0.836 1.064 |  -1.92   2.24   9.53 |   6.60   0.43 | 0: 
gyro drifts 0.3 deg/s per minute   50cm      0/15 |   2.07   1.83 |    5.1    3.2 |  1.26  1.26 |  2.32  1.84 | 0.864 1.067 |  -1.96   2.21   9.81 |   6.48   0.42 | 0: 
gyro drifts 1.2 deg/s per minute   50cm     14/15 |   2.82   7.76 |    7.5    9.9 |  1.29  1.28 |  2.28  2.04 | 0.884 1.077 |  -1.93   2.43   8.93 |   6.36   0.41 | 19: circle-bank-least=-7.08[-5,5] circle-attitude=6.78[0,4] circle-bank-least=-7.82[-5,5] circle-attitude=7.34[0,4] circle-bank-least=-7.08[-5,5] circle-attitude=6.89[0,4] circle-bank-least=-7.06[-5,5] circle-attitude=6.74[0,4] circle-bank-least=-6.94[-5,5] circle-attitude=6.75[0,4] circle-attitude=6.81[0,5.4] circle-attitude=6.88[0
accel drifts 0.12 m/s2 per minute  50cm      0/15 |   2.08   0.90 |    5.9    2.6 |  1.21  1.25 |  2.27  1.83 | 0.830 1.066 |  -1.93   2.00   9.35 |   6.52   0.44 | 0: 
2 % of samples lost                50cm      0/15 |   2.81   1.89 |    7.2    5.6 |  1.26  1.26 |  2.20  2.15 | 0.843 1.065 |  -1.94   2.39   8.85 |   6.49   0.43 | 0: 
10 % of samples lost               50cm      8/15 |   3.55   4.67 |    9.8   18.0 |  1.30  1.21 |  2.39  3.10 | 0.837 1.068 |  -2.07   2.31   7.12 |   7.00   0.43 | 8: est-position=8.51[0,7] est-position=9.62[0,7] est-position=7.31[0,7] est-position=7.38[0,7] est-position=8.77[0,7] est-position=7.66[0,7] est-position=7.96[0,7] est-position=9.53[0,7] 
gyro and accel scale +2 %          EasyStar  0/15 |   1.54   1.08 |    5.5    4.3 |  1.00  1.37 |  2.46  2.00 | 0.863 1.050 |  -1.75   2.52   3.11 |   3.35   0.50 | 0: 
gyro scale -2 %                    EasyStar  0/15 |   1.51   1.01 |    5.4    4.6 |  1.00  1.42 |  2.50  2.21 | 0.865 1.050 |  -1.73   2.61   3.19 |   3.53   0.51 | 0: 
gyro drifts 0.3 deg/s per minute   EasyStar  0/15 |   1.24   2.09 |    5.5    3.6 |  1.00  1.30 |  2.53  2.61 | 0.867 1.052 |  -1.74   2.42   2.95 |   3.41   0.50 | 0: 
gyro drifts 1.2 deg/s per minute   EasyStar 15/15 |   3.27   8.47 |    7.8   11.8 |  1.06  1.35 |  2.52  3.14 | 0.873 1.060 |  -1.78   3.06   2.82 |   3.30   0.48 | 20: circle-bank-least=-7.65[-5,5] circle-attitude=7.36[0,4] circle-bank-least=-8.10[-5,5] circle-attitude=7.66[0,4] circle-bank-least=-7.93[-5,5] circle-attitude=7.58[0,4] circle-bank-least=-7.94[-5,5] circle-attitude=7.50[0,4] circle-bank-least=-7.80[-5,5] circle-attitude=7.43[0,4] circle-attitude=7.37[0,5.4] circle-attitude=7.84[0
accel drifts 0.12 m/s2 per minute  EasyStar  0/15 |   1.74   0.76 |    5.7    3.3 |  0.97  1.46 |  2.36  1.93 | 0.864 1.052 |  -1.93   2.32   3.16 |   3.45   0.50 | 0: 
2 % of samples lost                EasyStar  0/15 |   1.37   0.98 |    5.3    5.0 |  1.02  1.36 |  2.52  2.35 | 0.867 1.051 |  -1.71   2.66   3.05 |   3.50   0.51 | 0: 
10 % of samples lost               EasyStar 10/15 |   3.47   2.32 |    7.3   14.8 |  1.04  1.32 |  2.91  3.99 | 0.883 1.053 |  -1.74   2.94   3.01 |   3.74   0.50 | 10: est-position=10.62[0,7] est-position=11.87[0,7] est-position=9.61[0,7] est-position=9.16[0,7] est-position=10.98[0,7] est-position=8.39[0,7] est-position=9.10[0,7] est-position=7.47[0,7] est-position=8.58[0,7] est-position=8.27[0,7] 
```

`out_imu3.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
tone 10 m/s2, 4 deg/s at full thr. 50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.95 | 0.839 1.064 |  -1.91   2.25   9.63 |   6.50   0.43 | 0: 
tone 30 m/s2, 11 deg/s at full thr. 50cm      0/15 |   2.24   0.89 |    5.0    2.4 |  1.25  1.30 |  2.29  1.95 | 0.839 1.064 |  -1.91   2.25   9.66 |   6.50   0.43 | 0: 
tone 60 m/s2, 23 deg/s at full thr. 50cm      0/15 |   2.27   0.89 |    4.9    2.5 |  1.25  1.30 |  2.29  1.96 | 0.841 1.064 |  -1.91   2.23   9.64 |   6.46   0.43 | 0: 
tone 30 m/s2 fixed at 203 Hz       50cm      0/15 |   2.25   0.88 |    5.0    2.3 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
tone 30 m/s2 fixed at 397 Hz       50cm      0/15 |   2.26   0.88 |    5.1    2.3 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.92   2.25   9.64 |   6.51   0.43 | 0: 
tone 60 m/s2, sensor range 4 g     50cm     15/15 |  55.11   6.77 |   36.1 1000000000.0 | 1000000000.00 1000000000.00 |  9.19  5.17 | 0.000 1.091 | -30.07   6.84  55.81 |  16.17   1.17 | 129: level-h-low=-7.34[-2.5,2.5] est-attitude=11.98[0,4] stick-back-climbs=0.00[1,1] level-h-low=-8.44[-2.5,2.5] est-attitude=11.70[0,4] stick-back-climbs=0.00[1,1] level-h-low=-8.08[-2.5,2.5] est-attitude=11.90[0,4] stick-back-climbs=0.00[1,1] level-h-low=-8.67[-2.5,2.5] est-attitude=11.01[0,4] stick-back-climbs=0.00[1,1] level-h-lo
white 30 m/s2, 17 deg/s per 1 kHz  50cm      3/15 |   6.48   3.73 |   14.3    4.7 |  1.28  1.54 |  2.37  1.95 | 0.822 1.067 |  -2.22   2.11  10.05 |   6.77   0.47 | 3: est-attitude=6.48[0,4] est-attitude=5.17[0,4] est-attitude=5.56[0,5] 
tone 10 m/s2, 4 deg/s at full thr. EasyStar  0/15 |   1.44   0.96 |    5.4    2.6 |  1.01  1.37 |  2.50  2.05 | 0.863 1.050 |  -1.73   2.58   3.10 |   3.45   0.51 | 0: 
tone 30 m/s2, 11 deg/s at full thr. EasyStar  0/15 |   1.44   0.96 |    5.4    2.6 |  1.01  1.38 |  2.50  2.04 | 0.864 1.050 |  -1.73   2.58   3.14 |   3.45   0.51 | 0: 
tone 60 m/s2, 23 deg/s at full thr. EasyStar  0/15 |   1.45   0.97 |    5.3    2.6 |  1.01  1.38 |  2.50  2.03 | 0.864 1.050 |  -1.73   2.57   3.05 |   3.43   0.51 | 0: 
tone 30 m/s2 fixed at 203 Hz       EasyStar  0/15 |   1.46   0.96 |    5.4    2.6 |  1.01  1.36 |  2.50  2.08 | 0.863 1.050 |  -1.73   2.58   3.05 |   3.45   0.51 | 0: 
tone 30 m/s2 fixed at 397 Hz       EasyStar  0/15 |   1.46   0.96 |    5.4    2.6 |  1.00  1.36 |  2.49  2.07 | 0.864 1.050 |  -1.73   2.58   3.06 |   3.45   0.50 | 0: 
tone 60 m/s2, sensor range 4 g     EasyStar 15/15 |  15.17  10.10 |   46.1   24.4 | 55.46 11.72 |  7.61  7.79 | 0.889 1.076 | -29.89  10.16   5.61 |   2.99   0.40 | 37: level-h-low=-2.95[-2.5,2.5] est-attitude=13.29[0,4] circles=0.00[1,1] circle-bank-most=38.89[-5,5] circle-h-low=-29.86[-3,3] circle-h-high=9.00[-3,3] circle-attitude=10.10[0,4] stick-back-climbs=0.00[1,1] level-h-low=-3.69[-2.5,2.5] est-attitude=13.07[0,4] level-h-low=-3.32[-2.5,2.5] est-attitude=14.37[0,4] circle-bank-least=-5.
white 30 m/s2, 17 deg/s per 1 kHz  EasyStar  3/15 |   5.84   2.10 |   11.8    4.1 |  1.06  1.32 |  2.62  2.86 | 0.870 1.052 |  -1.81   2.20   3.14 |   3.52   0.48 | 3: est-attitude=5.84[0,4] est-attitude=4.02[0,4] est-attitude=5.58[0,5] 
```

`out_imu4.txt`

```
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
simulator's fault: silent                50cm     | fallback  land  |  0.00  1.09  1.01 |  -29.8    0.1 |  24.7  17.0  1.94 |  28.7   0.1 | -1.0/-1.0/-1.0/-1.0    | 5: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] h-range=29.97[0,9] bank=17.00[0,15] attitude=24.73[0,8] 
repeats its last sample                  50cm     | fallback  land  |  0.00  1.08  1.13 |  -29.8    0.1 |  56.2  15.9 18.62 |   1.3   0.1 | 4.1/-1.0/-1.0/7.5      | 5: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] h-range=29.93[0,9] bank=15.86[0,15] attitude=56.22[0,8] 
roll gyro jumps 2 deg/s                  50cm     | autopilot fly   |  0.89  1.24  1.10 |   -1.2    0.5 |  12.3   7.8  4.09 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: attitude=12.34[0,8] 
roll gyro jumps 5 deg/s                  50cm     | autopilot fly   |  0.93  1.35  1.16 |   -2.3    0.4 |  24.5  12.4  7.98 |   1.1  -1.0 | -1.0/-1.0/-1.0/21.7    | 2: v-high=1.35[0.9,1.35] attitude=24.47[0,8] 
roll gyro jumps 20 deg/s                 50cm     | autopilot CRASH |  0.00  2.26  1.89 |  -29.8    0.2 |  62.8  29.3  9.26 |   0.9  -1.0 | 3.2/-1.0/-1.0/4.3      | 6: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] v-high=2.26[0.9,1.35] h-range=30.02[0,9] bank=29.26[0,15] attitude=62.82[0,8] 
sideways accel jumps 1 m/s2              50cm     | autopilot fly   |  0.89  1.16  1.06 |   -1.3    0.4 |   4.8   7.2  1.26 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
sideways accel jumps 3 m/s2              50cm     | autopilot fly   |  0.88  1.33  1.11 |   -1.6    0.6 |   8.5  11.3  6.81 |   1.0  -1.0 | 2.9/-1.0/-1.0/-1.0     | 1: attitude=8.50[0,8] 
rescue, right (the test)                 50cm     | recovered from   50.6 deg | bank after 4 s  32.7 | height lost   1.6 m | speed  5.5.. 8.7 m/s | peak rate   132 deg/s,  1.7 g | attitude error   1.4 deg | bands missed 0
  gyro range 250 deg/s                   50cm     | recovered from   50.6 deg | bank after 4 s  32.7 | height lost   1.6 m | speed  5.5.. 8.7 m/s | peak rate   132 deg/s,  1.7 g | attitude error   1.4 deg | bands missed 0
  scale 2 %, rolled 2 deg, arm           50cm     | recovered from   50.6 deg | bank after 4 s  30.4 | height lost   1.5 m | speed  5.5.. 8.7 m/s | peak rate   130 deg/s,  1.7 g | attitude error   2.8 deg | bands missed 0
rescue, left (the test)                  50cm     | recovered from  -50.6 deg | bank after 4 s  32.7 | height lost   1.7 m | speed  5.5.. 8.3 m/s | peak rate   131 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  gyro range 250 deg/s                   50cm     | recovered from  -50.6 deg | bank after 4 s  32.7 | height lost   1.7 m | speed  5.5.. 8.3 m/s | peak rate   131 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  scale 2 %, rolled 2 deg, arm           50cm     | recovered from  -50.6 deg | bank after 4 s  34.9 | height lost   1.7 m | speed  5.5.. 8.4 m/s | peak rate   132 deg/s,  1.6 g | attitude error   4.7 deg | bands missed 0
simulator's fault: silent                EasyStar | fallback  land  |  0.00  1.17  1.03 |  -30.0    0.3 |  17.2  15.8  3.50 |  29.2   0.1 | -1.0/-1.0/-1.0/-1.0    | 5: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] h-range=30.31[0,9] bank=15.82[0,15] attitude=17.18[0,8] 
repeats its last sample                  EasyStar | fallback  land  |  0.00  1.18  1.04 |  -30.0    0.3 |  19.7  15.8 17.89 |   0.6   0.1 | 12.4/-1.0/-1.0/13.3    | 5: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] h-range=30.31[0,9] bank=15.82[0,15] attitude=19.73[0,8] 
roll gyro jumps 2 deg/s                  EasyStar | autopilot fly   |  0.97  1.19  1.09 |   -1.4    0.5 |  10.1   6.7  4.28 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: attitude=10.08[0,8] 
roll gyro jumps 5 deg/s                  EasyStar | autopilot fly   |  0.90  1.41  1.12 |   -3.1    0.3 |  22.7  14.4  8.24 |   0.8  -1.0 | 6.2/-1.0/-1.0/23.1     | 2: v-high=1.41[0.9,1.35] attitude=22.72[0,8] 
roll gyro jumps 20 deg/s                 EasyStar | fallback  CRASH |  0.00  2.57  3.12 |  -29.9    0.3 | 149.3  66.4  7.23 | 128.4   5.9 | 3.2/9.2/5.9/4.2 A-latched | 6: keeps-flying=0.00[1,1] v-low=0.00[0.7,1.1] v-high=2.57[0.9,1.35] h-range=30.24[0,9] bank=66.37[0,15] attitude=149.27[0,8] 
sideways accel jumps 1 m/s2              EasyStar | autopilot fly   |  0.89  1.12  1.05 |   -1.2    0.5 |   5.3   6.2  2.16 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
sideways accel jumps 3 m/s2              EasyStar | autopilot fly   |  0.96  1.24  1.11 |   -1.5    0.3 |   9.5   9.9  7.41 |   0.7  -1.0 | 2.8/-1.0/-1.0/-1.0     | 1: attitude=9.50[0,8] 
rescue, right (the test)                 EasyStar | recovered from   50.6 deg | bank after 4 s  32.1 | height lost   0.7 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   2.4 deg | bands missed 0
  gyro range 250 deg/s                   EasyStar | recovered from   50.6 deg | bank after 4 s  32.1 | height lost   0.7 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   2.4 deg | bands missed 0
  scale 2 %, rolled 2 deg, arm           EasyStar | recovered from   50.6 deg | bank after 4 s  29.5 | height lost   0.5 m | speed  8.8..11.2 m/s | peak rate    87 deg/s,  1.5 g | attitude error   4.5 deg | bands missed 0
rescue, left (the test)                  EasyStar | recovered from  -51.4 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  9.0..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  gyro range 250 deg/s                   EasyStar | recovered from  -51.4 deg | bank after 4 s  32.2 | height lost   0.7 m | speed  9.0..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   2.4 deg | bands missed 0
  scale 2 %, rolled 2 deg, arm           EasyStar | recovered from  -51.4 deg | bank after 4 s  34.7 | height lost   0.7 m | speed  8.6..11.2 m/s | peak rate    85 deg/s,  1.6 g | attitude error   5.0 deg | bands missed 0
```

### Compass

Source: `probe_compass.cpp`. Part 1: fixed offset and soft iron. Part 2: field of the motor current. Part 3: faults.

```
./build.sh probe_compass && for p in 1 2 3; do ./probe_compass $p > out_compass$p.txt; done
```

`out_compass1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
offset 0.1 of the field on x and y 50cm      0/15 |   2.70   1.45 |   24.3    7.8 |  1.25  1.16 |  3.39  2.31 | 0.855 1.085 |  -1.79   2.19   8.50 |   6.75   0.44 | 0: 
offset 0.3 of the field on x and y 50cm     11/15 |  12.10   4.48 |  142.5  180.0 |  1.29  1.93 | 22.54 22.15 | 0.902 1.178 |  -1.99   2.40  11.91 |   6.03   0.61 | 28: level-v-high=1.26[0.9,1.15] level-bank-right=6.07[-5,5] est-attitude=7.74[0,4] level-v-high=1.31[0.9,1.15] level-bank-right=6.50[-5,5] est-attitude=8.17[0,4] level-v-high=1.34[0.9,1.15] level-bank-right=6.56[-5,5] est-attitude=8.56[0,4] level-v-high=1.32[0.9,1.15] level-bank-right=5.93[-5,5] est-attitude=7.57[0,4] circle-attitud
offset 1.0 of the field on x and y 50cm     12/15 |  16.01   7.84 |  180.0  180.0 |  1.25  1.85 | 32.13 31.37 | 0.854 1.185 |  -2.73   2.10  13.65 |   6.74   0.58 | 50: level-v-high=1.36[0.9,1.15] level-bank-right=11.08[-5,5] est-attitude=14.23[0,4] est-position=10.94[0,7] circle-attitude=4.58[0,4] level-v-high=1.43[0.9,1.15] level-bank-right=11.21[-5,5] est-attitude=14.61[0,4] est-speed=0.93[0,0.9] est-position=11.06[0,7] circle-attitude=4.78[0,4] level-v-high=1.45[0.9,1.15] level-bank-right=1
soft iron +15 % x, -15 % y         50cm      0/15 |   2.38   1.05 |   11.5    6.7 |  1.25  1.28 |  2.76  2.10 | 0.839 1.068 |  -1.91   2.24   9.50 |   6.54   0.43 | 0: 
offset 0.1 of the field on x and y EasyStar  0/15 |   3.04   1.86 |   23.8    9.6 |  1.01  1.33 |  4.55  2.43 | 0.893 1.081 |  -1.51   2.17   4.40 |   3.12   0.45 | 0: 
offset 0.3 of the field on x and y EasyStar 10/15 |  13.18   5.17 |  150.6  180.0 |  0.99  1.69 | 21.06 22.96 | 0.850 1.139 |  -1.87   2.72  11.69 |   3.49   0.52 | 27: level-v-high=1.23[0.9,1.15] level-bank-right=8.43[-5,5] est-attitude=10.61[0,4] circle-attitude=4.35[0,4] level-v-high=1.29[0.9,1.15] level-bank-right=11.69[-5,5] est-attitude=13.18[0,4] est-speed=1.00[0,0.9] circle-bank-least=-5.64[-5,5] circle-attitude=4.78[0,4] level-v-high=1.25[0.9,1.15] level-bank-right=7.84[-5,5] est-attit
offset 1.0 of the field on x and y EasyStar  4/15 |  15.06   8.03 |  180.0  180.0 |  0.99  1.73 | 34.64 36.48 | 0.878 1.091 |  -3.55   2.28  12.34 |   3.24   0.52 | 9: level-v-high=1.35[0.9,1.31] est-attitude=10.72[0,5] circle-attitude=6.31[0,5.4] level-v-high=1.31[0.9,1.31] est-attitude=11.29[0,6] est-position=10.01[0,7] circle-attitude=8.03[0,6.8] est-attitude=15.06[0,6] est-position=7.24[0,7] 
soft iron +15 % x, -15 % y         EasyStar  0/15 |   1.63   1.44 |   12.8    7.7 |  1.01  1.50 |  3.30  2.82 | 0.864 1.054 |  -1.73   2.57   3.30 |   3.44   0.51 | 0: 
```

`out_compass2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
motor field 0.1 on y at full throttle 50cm      0/15 |   2.47   1.04 |    9.8    4.7 |  1.25  1.28 |  2.35  1.84 | 0.857 1.062 |  -1.99   2.21   7.90 |   6.31   0.40 | 0: 
motor field 0.3 on y at full throttle 50cm      0/15 |   2.88   1.58 |   17.2    8.4 |  1.26  1.26 |  3.43  2.16 | 0.851 1.071 |  -1.94   2.44   9.06 |   6.20   0.43 | 0: 
motor field 1.0 on y at full throttle 50cm      1/15 |   6.07   5.11 |   90.0   87.1 |  1.25  1.37 | 12.47 10.51 | 0.851 1.083 |  -2.05   2.46   8.76 |   6.30   0.47 | 1: est-attitude=6.07[0,6] 
motor field 0.3 on x and z         50cm      0/15 |   2.39   1.75 |   16.4   11.3 |  1.26  1.34 |  3.09  2.47 | 0.839 1.070 |  -1.90   2.27   9.52 |   6.52   0.43 | 0: 
motor field 0.1 on y at full throttle EasyStar  0/15 |   2.45   1.07 |    5.6    3.2 |  0.99  1.35 |  2.15  2.64 | 0.866 1.053 |  -1.65   2.51   3.97 |   3.25   0.47 | 0: 
motor field 0.3 on y at full throttle EasyStar  0/15 |   3.65   1.15 |    9.1    4.6 |  1.00  1.31 |  2.58  2.35 | 0.828 1.057 |  -1.58   2.29   4.99 |   3.53   0.51 | 0: 
motor field 1.0 on y at full throttle EasyStar  0/15 |   5.56   2.90 |   35.0   17.5 |  1.00  1.42 |  6.59  3.89 | 0.848 1.061 |  -1.74   2.46   5.49 |   3.45   0.51 | 0: 
motor field 0.3 on x and z         EasyStar  0/15 |   1.64   1.40 |    9.3    8.3 |  1.01  1.41 |  3.05  2.42 | 0.864 1.053 |  -1.71   2.65   3.26 |   3.44   0.50 | 0: 
```

`out_compass3.txt`

```

Faults in level flight. Seed 11, wind 2 m/s, watched for 60 s.
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
simulator's fault: silent                50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.5  1.00 |   1.0  -1.0 | -1.0/-1.0/-1.0/2.0     | 0: 
repeats its last reading                 50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.5  0.91 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
offset jumps by 0.3 of the field on y    50cm     | autopilot fly   |  0.91  1.28  1.14 |   -1.5    0.4 |   2.7   4.2  8.00 |   1.0  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
offset jumps by 1.0 of the field on y    50cm     | autopilot fly   |  0.91  1.14  1.06 |   -1.5    0.4 |   0.7   2.5  1.00 |   1.0  -1.0 | -1.0/-1.0/-1.0/2.0     | 0: 
simulator's fault: silent                EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.95 |   0.7  -1.0 | -1.0/-1.0/-1.0/2.0     | 0: 
repeats its last reading                 EasyStar | autopilot fly   |  0.90  1.14  1.06 |   -1.4    0.6 |   0.9   1.4  4.08 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
offset jumps by 0.3 of the field on y    EasyStar | autopilot fly   |  0.95  1.24  1.13 |   -1.6    0.6 |   3.5   3.0 10.10 |   0.7  -1.0 | -1.0/-1.0/-1.0/-1.0    | 0: 
offset jumps by 1.0 of the field on y    EasyStar | autopilot fly   |  0.90  1.11  1.05 |   -1.4    0.6 |   0.6   1.3  0.95 |   0.7  -1.0 | -1.0/-1.0/-1.0/2.0     | 0: 

Faults in the 20 degree circle. Seed 11, wind 2 m/s, watched for 60 s.
case                                     airframe | mode      phase |  vLow vHigh  vEst |   hLow  hHigh |  tilt  bank  wind |  hErr fallb | flagged after s G/B/A/C | bands of the test missed
simulator's fault: silent                50cm     | autopilot fly   |  0.94  1.20  1.10 |   -1.3    0.6 |   0.4  25.0  1.15 |   1.1  -1.0 | -1.0/-1.0/-1.0/2.0     | 1: bank=24.97[0,15] 
repeats its last reading                 50cm     | autopilot fly   |  0.95  1.21  1.10 |   -1.3    0.5 |   1.0  24.8  1.33 |   1.1  -1.0 | -1.0/-1.0/-1.0/4.2     | 1: bank=24.77[0,15] 
offset jumps by 0.3 of the field on y    50cm     | autopilot fly   |  0.96  1.22  1.10 |   -1.3    0.5 |   1.5  25.0  1.99 |   1.1  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=24.96[0,15] 
offset jumps by 1.0 of the field on y    50cm     | autopilot fly   |  0.96  1.22  1.10 |   -1.3    0.5 |   1.0  24.9  1.62 |   1.1  -1.0 | -1.0/-1.0/-1.0/5.1     | 1: bank=24.94[0,15] 
simulator's fault: silent                EasyStar | autopilot fly   |  0.94  1.16  1.08 |   -1.2    0.4 |   0.7  22.5  0.97 |   0.9  -1.0 | -1.0/-1.0/-1.0/2.0     | 1: bank=22.50[0,15] 
repeats its last reading                 EasyStar | autopilot fly   |  0.95  1.17  1.08 |   -1.3    0.3 |   1.2  23.0  1.92 |   0.9  -1.0 | -1.0/-1.0/-1.0/4.0     | 1: bank=22.96[0,15] 
offset jumps by 0.3 of the field on y    EasyStar | autopilot fly   |  0.95  1.23  1.09 |   -1.5    0.3 |   2.3  23.8  3.02 |   0.9  -1.0 | -1.0/-1.0/-1.0/-1.0    | 1: bank=23.82[0,15] 
offset jumps by 1.0 of the field on y    EasyStar | autopilot fly   |  0.95  1.19  1.08 |   -1.3    0.4 |   1.4  23.1  1.62 |   0.9  -1.0 | -1.0/-1.0/-1.0/7.6     | 1: bank=23.14[0,15] 
```

### Motor and battery

Source: `probe_drive.cpp`. Part 1: the autopilot with a slower, weaker or curved drive. The line 'the same with thrust x 0.65' for the 50 cm glider is not a result for the autopilot: the scripted hand climb at three-quarter throttle does not reach 30 m in 5 of 15 flights. Part 2: climb and power.

```
./build.sh probe_drive && ./probe_drive 1 > out_drive1.txt && ./probe_drive 2 > out_drive2.txt
```

`out_drive1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
thrust lags 0.15 s                 50cm      0/15 |   2.23   0.87 |    5.0    2.4 |  1.25  1.30 |  2.28  1.95 | 0.814 1.064 |  -2.00   2.35   9.69 |   7.12   0.47 | 0: 
thrust lags 0.50 s                 50cm      0/15 |   2.17   0.87 |    5.4    2.3 |  1.25  1.30 |  2.25  1.95 | 0.780 1.064 |  -2.14   2.56  10.17 |   8.15   0.55 | 0: 
thrust x 0.65 (cell nearly empty)  50cm      1/15 |   1.97   0.83 |    4.9    3.8 |  1.26  1.29 |  2.19  2.00 | 0.845 1.062 |  -2.37   2.45  16.59 |   6.71   0.44 | 1: level-bank-left=-16.59[-13,5] 
thrust follows throttle squared    50cm      0/15 |   2.59   0.90 |    5.4    2.6 |  1.27  1.29 |  2.08  1.79 | 0.809 1.061 |  -1.38   2.40   9.47 |   6.71   0.44 | 0: 
  the same with thrust x 0.65      50cm      5/15 |   1.20   0.54 | 1000000000.0 1000000000.0 | 1000000000.00 1000000000.00 |  1.17  0.99 | 0.904 0.688 |  -1.10   1.67   4.92 |   3.18   0.24 | 95: autopilot-flies=0.00[1,1] still-flying=0.00[1,1] level-h-low=999999990.00[-4.5,2.5] level-h-high=-1000000010.00[-2.5,4.5] level-v-low=156249997.67[0.61,1.1] level-v-high=-156249997.67[0.9,1.47] level-bank-left=1000000000.00[-13,5] level-bank-right=-1000000000.00[-5,13] est-attitude=-1000000000.00[0,6] est-speed=1000000000.00[0,2
thrust lags 0.15 s                 EasyStar  0/15 |   1.56   0.95 |    5.2    2.6 |  1.00  1.29 |  2.50  2.21 | 0.857 1.050 |  -1.78   2.70   2.97 |   3.89   0.56 | 0: 
thrust lags 0.50 s                 EasyStar  0/15 |   1.66   0.96 |    4.9    2.6 |  1.00  1.29 |  2.53  2.40 | 0.845 1.051 |  -1.99   2.99   2.93 |   4.43   0.64 | 0: 
thrust x 0.65 (cell nearly empty)  EasyStar  0/15 |   1.76   0.80 |    6.9    2.8 |  1.23  1.27 |  2.43  2.25 | 0.868 1.052 |  -1.80   2.63   3.00 |   3.42   0.51 | 0: 
thrust follows throttle squared    EasyStar  0/15 |   1.71   1.05 |    5.1    3.0 |  1.04  1.23 |  2.46  2.19 | 0.868 1.051 |  -1.76   2.70   3.32 |   3.54   0.52 | 0: 
  the same with thrust x 0.65      EasyStar  0/15 |   1.48   1.04 |    6.5    3.3 |  1.25  1.24 |  2.46  2.05 | 0.872 1.052 |  -1.92   2.58   2.61 |   3.50   0.52 | 0: 
```

`out_drive2.txt`

```
50cm     throttle 1.00, thrust x 1.00: climbs 1.76 m/s at 7.5 m/s, drawing 7.5 W
50cm     throttle 1.00, thrust x 0.80: climbs 1.37 m/s at 6.9 m/s, drawing 6.4 W
50cm     throttle 1.00, thrust x 0.65: climbs 1.03 m/s at 6.5 m/s, drawing 5.5 W
50cm     throttle 0.50, thrust x 1.00: climbs 0.65 m/s at 6.0 m/s, drawing 4.5 W
50cm     throttle 0.50, thrust x 0.65: does not reach 40 m in 120 s (height 24.9 m, flying)
50cm     level with the autopilot, wind 0, thrust x 1.00: 3.11 W at throttle 0.30 and 6.25 m/s -> 71 min on the simulator's 3.7 Wh, 57 min on 80 % of it
50cm     level with the autopilot, wind 4, thrust x 1.00: 3.20 W at throttle 0.33 and 6.94 m/s -> 69 min on the simulator's 3.7 Wh, 56 min on 80 % of it
EasyStar throttle 1.00, thrust x 1.00: climbs 3.69 m/s at 12.8 m/s, drawing 91.7 W
EasyStar throttle 1.00, thrust x 0.80: climbs 3.09 m/s at 11.6 m/s, drawing 76.6 W
EasyStar throttle 1.00, thrust x 0.65: climbs 2.52 m/s at 10.6 m/s, drawing 63.4 W
EasyStar throttle 0.50, thrust x 1.00: climbs 1.85 m/s at 9.4 m/s, drawing 48.8 W
EasyStar throttle 0.50, thrust x 0.65: climbs 0.97 m/s at 8.1 m/s, drawing 30.5 W
EasyStar level with the autopilot, wind 0, thrust x 1.00: 13.51 W at throttle 0.15 and 8.24 m/s -> 108 min on the simulator's 24.4 Wh, 87 min on 80 % of it
EasyStar level with the autopilot, wind 4, thrust x 1.00: 13.85 W at throttle 0.15 and 8.95 m/s -> 106 min on the simulator's 24.4 Wh, 85 min on 80 % of it
```

### Radio

Source: `probe_radio.cpp`. A scripted pilot climbs at 0.6 throttle and never lowers the throttle, so after a fallback the motor stays locked and the glider comes down: that is the supervisor's rule. Random loss applies from the start, which is why the 90 % line never arms.

```
./build.sh probe_radio && ./probe_radio > out_radio.txt
```

`out_radio.txt`

```
perfect link                                 50cm     | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top  61.5 m, end  61.5 m | worst bank  5.7 deg | flying
30 % of frames lost at random                50cm     | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top  61.5 m, end  61.5 m | worst bank  5.8 deg | flying
60 % of frames lost at random                50cm     | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top  61.5 m, end  61.5 m | worst bank  5.8 deg | flying
80 % of frames lost at random                50cm     | mode changes  2 (to autopilot 0, to fallback 1) | motor off for  2.9 of 55 s | motor locked at the end 1 | top  12.3 m, end   0.1 m | worst bank 113.0 deg | CRASHED
90 % of frames lost at random                50cm     | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top   2.6 m, end   0.1 m | worst bank 33.7 deg | CRASHED
fade of 0.4 s every 10 s                     50cm     | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top  61.5 m, end  61.5 m | worst bank  5.7 deg | flying
fade of 0.6 s every 10 s                     50cm     | mode changes  2 (to autopilot 0, to fallback 1) | motor off for  2.5 of 55 s | motor locked at the end 1 | top   7.6 m, end   0.1 m | worst bank 76.3 deg | CRASHED
fade of 1.0 s every 10 s                     50cm     | mode changes  2 (to autopilot 0, to fallback 1) | motor off for  2.5 of 55 s | motor locked at the end 1 | top   7.6 m, end   0.1 m | worst bank 76.3 deg | CRASHED
fade of 2.0 s every 10 s                     50cm     | mode changes  2 (to autopilot 0, to fallback 1) | motor off for  5.1 of 55 s | motor locked at the end 1 | top   7.6 m, end   0.1 m | worst bank 76.4 deg | CRASHED
perfect link                                 EasyStar | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top 142.8 m, end 142.8 m | worst bank  3.1 deg | flying
30 % of frames lost at random                EasyStar | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top 142.8 m, end 142.8 m | worst bank  3.2 deg | flying
60 % of frames lost at random                EasyStar | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top 142.8 m, end 142.8 m | worst bank  3.2 deg | flying
80 % of frames lost at random                EasyStar | mode changes  4 (to autopilot 2, to fallback 0) | motor off for 19.1 of 55 s | motor locked at the end 1 | top  24.7 m, end   0.3 m | worst bank 84.4 deg | CRASHED
90 % of frames lost at random                EasyStar | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top   2.0 m, end   0.1 m | worst bank  2.1 deg | CRASHED
fade of 0.4 s every 10 s                     EasyStar | mode changes  0 (to autopilot 0, to fallback 0) | motor off for  0.0 of 55 s | motor locked at the end 0 | top 142.8 m, end 142.8 m | worst bank  2.9 deg | flying
fade of 0.6 s every 10 s                     EasyStar | mode changes  4 (to autopilot 0, to fallback 2) | motor off for 12.6 of 55 s | motor locked at the end 1 | top  14.0 m, end   0.3 m | worst bank 71.7 deg | CRASHED
fade of 1.0 s every 10 s                     EasyStar | mode changes  4 (to autopilot 0, to fallback 2) | motor off for 12.0 of 55 s | motor locked at the end 1 | top  14.3 m, end   0.3 m | worst bank 67.8 deg | CRASHED
fade of 2.0 s every 10 s                     EasyStar | mode changes  4 (to autopilot 0, to fallback 2) | motor off for 12.7 of 55 s | motor locked at the end 1 | top  14.5 m, end   0.2 m | worst bank 66.5 deg | landed
```

### Hand before the throw

Source: `probe_hand.cpp`. Part 1: gyro offset and attitude error after the throw. Part 2: the 15 flights.

```
./build2.sh probe_hand && ./probe_hand 1 > out_hand1.txt && ./probe_hand 2 > out_hand2.txt
```

`out_hand1.txt`

```
After the throw: largest tilt error since the previous mark, and the gyro offset error at the mark.
still, as the simulator            50cm     held  3.0 s | aligned 1 | at the throw: tilt error  0.99 deg, gyro offset error  0.01 deg/s |  2 s:  1.14 deg, 0.07 deg/s |  5 s:  0.90 deg, 0.13 deg/s | 10 s:  1.21 deg, 0.11 deg/s | 20 s:  0.91 deg, 0.05 deg/s | 40 s:  0.88 deg, 0.01 deg/s | autopilot ready 8.1 s after the throw at 38 m
sway 1 deg/s                       50cm     held  3.0 s | aligned 1 | at the throw: tilt error  1.63 deg, gyro offset error  0.77 deg/s |  2 s:  1.67 deg, 0.81 deg/s |  5 s:  2.94 deg, 0.59 deg/s | 10 s:  3.09 deg, 0.23 deg/s | 20 s:  1.85 deg, 0.10 deg/s | 40 s:  1.39 deg, 0.06 deg/s | autopilot ready 8.0 s after the throw at 38 m
sway 2 deg/s                       50cm     held  3.0 s | aligned 1 | at the throw: tilt error  2.36 deg, gyro offset error  1.55 deg/s |  2 s:  3.06 deg, 1.55 deg/s |  5 s:  4.99 deg, 1.07 deg/s | 10 s:  4.99 deg, 0.40 deg/s | 20 s:  2.96 deg, 0.22 deg/s | 40 s:  1.97 deg, 0.12 deg/s | autopilot ready 8.0 s after the throw at 38 m
sway 2 deg/s                       50cm     held  5.0 s | aligned 1 | at the throw: tilt error  4.05 deg, gyro offset error  1.48 deg/s |  2 s:  4.00 deg, 1.18 deg/s |  5 s:  3.41 deg, 0.75 deg/s | 10 s:  3.02 deg, 0.34 deg/s | 20 s:  2.14 deg, 0.20 deg/s | 40 s:  1.36 deg, 0.09 deg/s | autopilot ready 8.1 s after the throw at 38 m
sway 2 deg/s                       50cm     held  9.0 s | aligned 1 | at the throw: tilt error  4.23 deg, gyro offset error  0.78 deg/s |  2 s:  4.11 deg, 0.72 deg/s |  5 s:  1.49 deg, 0.60 deg/s | 10 s:  1.58 deg, 0.38 deg/s | 20 s:  1.37 deg, 0.17 deg/s | 40 s:  1.24 deg, 0.06 deg/s | autopilot ready 8.1 s after the throw at 38 m
sway 4 deg/s                       50cm     held  3.0 s | aligned 1 | at the throw: tilt error  3.88 deg, gyro offset error  3.10 deg/s |  2 s:  5.86 deg, 3.03 deg/s |  5 s:  9.06 deg, 2.01 deg/s | 10 s:  8.90 deg, 0.75 deg/s | 20 s:  5.21 deg, 0.52 deg/s | 40 s:  3.15 deg, 0.23 deg/s | autopilot ready 8.0 s after the throw at 38 m
tremor 2 deg/s                     50cm     held  3.0 s | aligned 1 | at the throw: tilt error  0.98 deg, gyro offset error  0.01 deg/s |  2 s:  1.13 deg, 0.07 deg/s |  5 s:  0.90 deg, 0.13 deg/s | 10 s:  1.20 deg, 0.11 deg/s | 20 s:  0.91 deg, 0.05 deg/s | 40 s:  0.87 deg, 0.01 deg/s | autopilot ready 8.1 s after the throw at 38 m
sway 2 deg/s and tremor 2 deg/s    50cm     held  3.0 s | aligned 1 | at the throw: tilt error  2.34 deg, gyro offset error  1.55 deg/s |  2 s:  3.06 deg, 1.55 deg/s |  5 s:  4.99 deg, 1.07 deg/s | 10 s:  4.98 deg, 0.40 deg/s | 20 s:  2.95 deg, 0.22 deg/s | 40 s:  1.97 deg, 0.12 deg/s | autopilot ready 8.0 s after the throw at 38 m
still, as the simulator            EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  0.99 deg, gyro offset error  0.01 deg/s |  2 s:  1.14 deg, 0.07 deg/s |  5 s:  1.24 deg, 0.16 deg/s | 10 s:  1.57 deg, 0.18 deg/s | 20 s:  1.44 deg, 0.10 deg/s | 40 s:  1.07 deg, 0.01 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 1 deg/s                       EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  1.63 deg, gyro offset error  0.77 deg/s |  2 s:  1.72 deg, 0.80 deg/s |  5 s:  3.28 deg, 0.61 deg/s | 10 s:  3.55 deg, 0.29 deg/s | 20 s:  2.42 deg, 0.09 deg/s | 40 s:  1.50 deg, 0.07 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 2 deg/s                       EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  2.36 deg, gyro offset error  1.55 deg/s |  2 s:  2.98 deg, 1.54 deg/s |  5 s:  5.34 deg, 1.10 deg/s | 10 s:  5.55 deg, 0.46 deg/s | 20 s:  3.66 deg, 0.18 deg/s | 40 s:  1.99 deg, 0.16 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 2 deg/s                       EasyStar held  5.0 s | aligned 1 | at the throw: tilt error  4.05 deg, gyro offset error  1.48 deg/s |  2 s:  4.00 deg, 1.17 deg/s |  5 s:  2.91 deg, 0.76 deg/s | 10 s:  2.87 deg, 0.33 deg/s | 20 s:  2.27 deg, 0.16 deg/s | 40 s:  1.32 deg, 0.11 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 2 deg/s                       EasyStar held  9.0 s | aligned 1 | at the throw: tilt error  4.23 deg, gyro offset error  0.78 deg/s |  2 s:  4.11 deg, 0.72 deg/s |  5 s:  1.41 deg, 0.59 deg/s | 10 s:  1.65 deg, 0.34 deg/s | 20 s:  1.54 deg, 0.14 deg/s | 40 s:  1.24 deg, 0.06 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 4 deg/s                       EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  3.88 deg, gyro offset error  3.10 deg/s |  2 s:  5.51 deg, 3.01 deg/s |  5 s:  9.36 deg, 2.06 deg/s | 10 s:  9.39 deg, 0.83 deg/s | 20 s:  6.15 deg, 0.47 deg/s | 40 s:  3.02 deg, 0.34 deg/s | autopilot ready 4.7 s after the throw at 72 m
tremor 2 deg/s                     EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  0.98 deg, gyro offset error  0.01 deg/s |  2 s:  1.13 deg, 0.07 deg/s |  5 s:  1.23 deg, 0.16 deg/s | 10 s:  1.56 deg, 0.18 deg/s | 20 s:  1.43 deg, 0.10 deg/s | 40 s:  1.07 deg, 0.01 deg/s | autopilot ready 4.7 s after the throw at 72 m
sway 2 deg/s and tremor 2 deg/s    EasyStar held  3.0 s | aligned 1 | at the throw: tilt error  2.34 deg, gyro offset error  1.55 deg/s |  2 s:  2.98 deg, 1.54 deg/s |  5 s:  5.33 deg, 1.10 deg/s | 10 s:  5.54 deg, 0.46 deg/s | 20 s:  3.65 deg, 0.18 deg/s | 40 s:  1.99 deg, 0.16 deg/s | autopilot ready 4.7 s after the throw at 72 m
```

`out_hand2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
sway 2 deg/s                       50cm      0/15 |   2.33   0.90 |    6.2    2.7 |  1.25  1.25 |  2.15  1.95 | 0.815 1.064 |  -1.93   2.25   9.03 |   6.54   0.43 | 0: 
sway 4 deg/s                       50cm      0/15 |   2.88   0.81 |    8.0    3.3 |  1.26  1.31 |  2.13  1.97 | 0.814 1.070 |  -1.90   2.17   8.38 |   6.63   0.45 | 0: 
tremor 2 deg/s                     50cm      0/15 |   2.24   0.88 |    5.0    2.4 |  1.25  1.30 |  2.28  1.94 | 0.838 1.064 |  -1.91   2.25   9.64 |   6.51   0.43 | 0: 
sway 2 deg/s and tremor 2 deg/s    50cm      0/15 |   2.32   0.90 |    6.2    2.7 |  1.25  1.25 |  2.15  1.95 | 0.815 1.064 |  -1.93   2.25   9.04 |   6.54   0.43 | 0: 
sway 2 deg/s                       EasyStar  0/15 |   1.91   0.95 |    5.3    2.6 |  1.00  1.28 |  2.73  2.29 | 0.863 1.051 |  -1.73   2.59   2.94 |   3.47   0.51 | 0: 
sway 4 deg/s                       EasyStar  0/15 |   2.88   1.05 |    6.1    2.8 |  1.00  1.27 |  2.64  2.31 | 0.863 1.050 |  -1.70   2.59   2.85 |   3.52   0.52 | 0: 
tremor 2 deg/s                     EasyStar  0/15 |   1.44   0.96 |    5.4    2.6 |  1.00  1.37 |  2.49  2.06 | 0.863 1.050 |  -1.73   2.58   3.08 |   3.45   0.50 | 0: 
sway 2 deg/s and tremor 2 deg/s    EasyStar  0/15 |   1.90   0.96 |    5.3    2.6 |  1.00  1.28 |  2.73  2.30 | 0.863 1.051 |  -1.73   2.59   2.95 |   3.47   0.51 | 0: 
```

### Touchdown

Source: `probe_touchdown.cpp`. The radio-loss flight of the test to the ground, then what the estimator believes.

```
./build.sh probe_touchdown && ./probe_touchdown > out_touchdown.txt
```

`out_touchdown.txt`

```
50cm seed 5: landed after 63.2 s; true speed over the ground at touchdown 5.76 m/s, believed 5.74 m/s
     0.02 s after: believed speed  5.57 m/s, believed airspeed  6.76, wind estimate  1.34 m/s, height error  0.11 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed  5.58 m/s, believed airspeed  6.76, wind estimate  1.31 m/s, height error  0.04 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed  5.55 m/s, believed airspeed  6.73, wind estimate  1.28 m/s, height error -0.15 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed  5.47 m/s, believed airspeed  6.68, wind estimate  1.30 m/s, height error -0.17 m, tilt error   0.5 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  4.92 m/s, believed airspeed  6.25, wind estimate  1.42 m/s, height error  0.03 m, tilt error   0.7 deg, status 0, GNSS ok 1, airspeed ok 0
     5.00 s after: believed speed  3.64 m/s, believed airspeed  4.90, wind estimate  1.40 m/s, height error  0.12 m, tilt error   1.8 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  0.21 m/s, believed airspeed  1.28, wind estimate  1.49 m/s, height error -0.01 m, tilt error   1.4 deg, status 4, GNSS ok 1, airspeed ok 0
    20.00 s after: believed speed  0.04 m/s, believed airspeed  1.51, wind estimate  1.49 m/s, height error -0.11 m, tilt error   0.9 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.01 m/s, believed airspeed  1.49, wind estimate  1.49 m/s, height error -0.10 m, tilt error   0.8 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.03 m/s, believed airspeed  1.47, wind estimate  1.49 m/s, height error  0.16 m, tilt error   0.6 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.03 m/s, believed airspeed  1.49, wind estimate  1.49 m/s, height error -0.56 m, tilt error   0.6 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 6.69 s; status 'landed' (4) after 6.69 s (-1 = not within 160 s)
50cm seed 6: landed after 58.1 s; true speed over the ground at touchdown 6.59 m/s, believed 6.64 m/s
     0.02 s after: believed speed  6.46 m/s, believed airspeed  6.70, wind estimate  1.01 m/s, height error -0.23 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed  6.45 m/s, believed airspeed  6.69, wind estimate  0.97 m/s, height error -0.30 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed  6.42 m/s, believed airspeed  6.67, wind estimate  0.89 m/s, height error -0.43 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed  6.36 m/s, believed airspeed  6.65, wind estimate  0.89 m/s, height error -0.46 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  5.82 m/s, believed airspeed  6.25, wind estimate  0.97 m/s, height error -0.36 m, tilt error   0.6 deg, status 0, GNSS ok 1, airspeed ok 1
     5.00 s after: believed speed  5.43 m/s, believed airspeed  5.86, wind estimate  1.04 m/s, height error -0.19 m, tilt error   0.7 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  0.37 m/s, believed airspeed  0.96, wind estimate  1.06 m/s, height error  0.03 m, tilt error   2.6 deg, status 4, GNSS ok 1, airspeed ok 0
    20.00 s after: believed speed  0.03 m/s, believed airspeed  1.05, wind estimate  1.03 m/s, height error  0.02 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.04 m/s, believed airspeed  1.05, wind estimate  1.03 m/s, height error -0.43 m, tilt error   0.6 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.06 m/s, believed airspeed  1.00, wind estimate  1.03 m/s, height error -0.26 m, tilt error   0.3 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.05 m/s, believed airspeed  1.05, wind estimate  1.03 m/s, height error -0.49 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 7.86 s; status 'landed' (4) after 7.86 s (-1 = not within 160 s)
50cm seed 7: landed after 60.5 s; true speed over the ground at touchdown 5.78 m/s, believed 5.67 m/s
     0.02 s after: believed speed  5.49 m/s, believed airspeed  6.58, wind estimate  1.61 m/s, height error  0.10 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed  5.53 m/s, believed airspeed  6.60, wind estimate  1.56 m/s, height error -0.04 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed  5.42 m/s, believed airspeed  6.53, wind estimate  1.44 m/s, height error -0.31 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed  5.27 m/s, believed airspeed  6.43, wind estimate  1.38 m/s, height error -0.39 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  4.70 m/s, believed airspeed  5.99, wind estimate  1.43 m/s, height error -0.15 m, tilt error   0.9 deg, status 0, GNSS ok 1, airspeed ok 0
     5.00 s after: believed speed  3.54 m/s, believed airspeed  4.33, wind estimate  1.75 m/s, height error -0.01 m, tilt error   2.3 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  0.17 m/s, believed airspeed  1.61, wind estimate  1.72 m/s, height error -0.09 m, tilt error   1.4 deg, status 4, GNSS ok 1, airspeed ok 0
    20.00 s after: believed speed  0.05 m/s, believed airspeed  1.75, wind estimate  1.71 m/s, height error -0.40 m, tilt error   0.8 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.02 m/s, believed airspeed  1.70, wind estimate  1.71 m/s, height error -0.55 m, tilt error   0.6 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.05 m/s, believed airspeed  1.71, wind estimate  1.71 m/s, height error -0.25 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.03 m/s, believed airspeed  1.73, wind estimate  1.71 m/s, height error -0.38 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 6.54 s; status 'landed' (4) after 6.55 s (-1 = not within 160 s)
EasyStar seed 5: landed after 51.7 s; true speed over the ground at touchdown 9.31 m/s, believed 9.21 m/s
     0.02 s after: believed speed  9.03 m/s, believed airspeed  8.74, wind estimate  1.64 m/s, height error  0.16 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed  9.03 m/s, believed airspeed  8.73, wind estimate  1.59 m/s, height error  0.09 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed  9.03 m/s, believed airspeed  8.73, wind estimate  1.47 m/s, height error -0.06 m, tilt error   0.6 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed  8.98 m/s, believed airspeed  8.71, wind estimate  1.38 m/s, height error -0.09 m, tilt error   0.7 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  8.60 m/s, believed airspeed  8.43, wind estimate  1.31 m/s, height error  0.06 m, tilt error   0.7 deg, status 0, GNSS ok 1, airspeed ok 0
     5.00 s after: believed speed  8.45 m/s, believed airspeed  8.28, wind estimate  1.21 m/s, height error  0.27 m, tilt error   0.4 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  8.19 m/s, believed airspeed  8.02, wind estimate  1.13 m/s, height error  0.11 m, tilt error   0.3 deg, status 2, GNSS ok 0, airspeed ok 0
    20.00 s after: believed speed  0.05 m/s, believed airspeed  0.92, wind estimate  0.92 m/s, height error  0.01 m, tilt error   0.4 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.05 m/s, believed airspeed  0.91, wind estimate  0.91 m/s, height error -0.13 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.03 m/s, believed airspeed  0.91, wind estimate  0.91 m/s, height error  0.10 m, tilt error   0.4 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.08 m/s, believed airspeed  0.88, wind estimate  0.91 m/s, height error -0.35 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 13.77 s; status 'landed' (4) after 13.78 s (-1 = not within 160 s)
EasyStar seed 6: landed after 48.4 s; true speed over the ground at touchdown 10.27 m/s, believed 10.41 m/s
     0.02 s after: believed speed 10.24 m/s, believed airspeed  9.07, wind estimate  1.50 m/s, height error -0.31 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed 10.23 m/s, believed airspeed  9.06, wind estimate  1.47 m/s, height error -0.34 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed 10.23 m/s, believed airspeed  9.07, wind estimate  1.43 m/s, height error -0.40 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed 10.18 m/s, believed airspeed  9.05, wind estimate  1.37 m/s, height error -0.40 m, tilt error   0.2 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  9.64 m/s, believed airspeed  8.67, wind estimate  1.27 m/s, height error -0.28 m, tilt error   0.5 deg, status 0, GNSS ok 1, airspeed ok 0
     5.00 s after: believed speed  9.32 m/s, believed airspeed  8.34, wind estimate  1.27 m/s, height error -0.29 m, tilt error   0.5 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  8.10 m/s, believed airspeed  6.72, wind estimate  1.58 m/s, height error -0.22 m, tilt error   1.7 deg, status 2, GNSS ok 0, airspeed ok 0
    20.00 s after: believed speed  0.12 m/s, believed airspeed  1.32, wind estimate  1.21 m/s, height error  0.02 m, tilt error   0.2 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.06 m/s, believed airspeed  1.19, wind estimate  1.21 m/s, height error -0.27 m, tilt error   0.7 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.06 m/s, believed airspeed  1.19, wind estimate  1.21 m/s, height error -0.42 m, tilt error   0.6 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.04 m/s, believed airspeed  1.20, wind estimate  1.21 m/s, height error -0.20 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 13.75 s; status 'landed' (4) after 13.76 s (-1 = not within 160 s)
EasyStar seed 7: landed after 55.0 s; true speed over the ground at touchdown 7.64 m/s, believed 7.66 m/s
     0.02 s after: believed speed  7.49 m/s, believed airspeed  8.85, wind estimate  1.46 m/s, height error  0.17 m, tilt error   0.5 deg, status 0, GNSS ok 1, airspeed ok 1
     0.10 s after: believed speed  7.49 m/s, believed airspeed  8.86, wind estimate  1.46 m/s, height error  0.14 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     0.50 s after: believed speed  7.51 m/s, believed airspeed  8.89, wind estimate  1.48 m/s, height error  0.04 m, tilt error   0.5 deg, status 0, GNSS ok 1, airspeed ok 1
     1.00 s after: believed speed  7.48 m/s, believed airspeed  8.90, wind estimate  1.53 m/s, height error  0.04 m, tilt error   0.4 deg, status 0, GNSS ok 1, airspeed ok 1
     2.00 s after: believed speed  6.90 m/s, believed airspeed  8.50, wind estimate  1.70 m/s, height error  0.03 m, tilt error   0.3 deg, status 0, GNSS ok 1, airspeed ok 0
     5.00 s after: believed speed  6.58 m/s, believed airspeed  8.22, wind estimate  1.77 m/s, height error  0.14 m, tilt error   0.4 deg, status 2, GNSS ok 0, airspeed ok 0
    10.00 s after: believed speed  0.16 m/s, believed airspeed  1.71, wind estimate  1.80 m/s, height error -0.03 m, tilt error   4.6 deg, status 4, GNSS ok 1, airspeed ok 0
    20.00 s after: believed speed  0.05 m/s, believed airspeed  1.90, wind estimate  1.85 m/s, height error -0.24 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
    40.00 s after: believed speed  0.08 m/s, believed airspeed  1.86, wind estimate  1.85 m/s, height error -0.54 m, tilt error   0.5 deg, status 4, GNSS ok 1, airspeed ok 0
    80.00 s after: believed speed  0.06 m/s, believed airspeed  1.90, wind estimate  1.85 m/s, height error -0.11 m, tilt error   0.4 deg, status 4, GNSS ok 1, airspeed ok 0
   160.00 s after: believed speed  0.01 m/s, believed airspeed  1.86, wind estimate  1.85 m/s, height error -0.46 m, tilt error   0.3 deg, status 4, GNSS ok 1, airspeed ok 0
   believed speed below 1 m/s after 9.63 s; status 'landed' (4) after 9.63 s (-1 = not within 160 s)
```

### Undriven propeller

Source: `probe_prop.c`. The flight model alone, glide with the motor off, drag area of the body raised by a share of the propeller disc.

```
gcc -O2 -I/work/AI-glider/sim/include probe_prop.c /work/realism-review/build/sim/libglider_sim.a -lm -o probe_prop && ./probe_prop > out_prop.txt
```

`out_prop.txt`

```
50 cm     propeller 100 mm, coefficient 0.00: drag area 0.00000 m2 (body 0.00088) | speed  5.90 m/s | sink 0.855 m/s | glide ratio  6.83
50 cm     propeller 100 mm, coefficient 0.10: drag area 0.00079 m2 (body 0.00088) | speed  5.90 m/s | sink 0.975 m/s | glide ratio  5.96
50 cm     propeller 100 mm, coefficient 0.20: drag area 0.00157 m2 (body 0.00088) | speed  5.88 m/s | sink 1.094 m/s | glide ratio  5.29
50 cm     propeller 100 mm, coefficient 0.30: drag area 0.00236 m2 (body 0.00088) | speed  5.87 m/s | sink 1.210 m/s | glide ratio  4.75
50 cm*    propeller  65 mm, coefficient 0.00: drag area 0.00000 m2 (body 0.00088) | speed  5.90 m/s | sink 0.855 m/s | glide ratio  6.83
50 cm*    propeller  65 mm, coefficient 0.10: drag area 0.00033 m2 (body 0.00088) | speed  5.90 m/s | sink 0.906 m/s | glide ratio  6.43
50 cm*    propeller  65 mm, coefficient 0.20: drag area 0.00066 m2 (body 0.00088) | speed  5.90 m/s | sink 0.957 m/s | glide ratio  6.08
50 cm*    propeller  65 mm, coefficient 0.30: drag area 0.00100 m2 (body 0.00088) | speed  5.89 m/s | sink 1.007 m/s | glide ratio  5.76
EasyStar  propeller 178 mm, coefficient 0.00: drag area 0.00000 m2 (body 0.00504) | speed  8.16 m/s | sink 0.829 m/s | glide ratio  9.79
EasyStar  propeller 178 mm, coefficient 0.10: drag area 0.00249 m2 (body 0.00504) | speed  8.16 m/s | sink 0.938 m/s | glide ratio  8.63
EasyStar  propeller 178 mm, coefficient 0.20: drag area 0.00498 m2 (body 0.00504) | speed  8.15 m/s | sink 1.047 m/s | glide ratio  7.72
EasyStar  propeller 178 mm, coefficient 0.30: drag area 0.00747 m2 (body 0.00504) | speed  8.14 m/s | sink 1.154 m/s | glide ratio  6.98
```

### All terms at once

Source: `probe_combined.cpp`. Sizes in the source (`install`). Then one group left out at a time.

```
./build2.sh probe_combined && for p in 1 2 3; do ./probe_combined $p > out_combined$p.txt; done
```

`out_combined1.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
all terms together                 50cm      1/15 |   3.73   3.90 |   30.3    8.9 |  1.57  1.55 |  4.67  2.41 | 0.793 1.043 |  -3.00   1.39  11.64 |   8.65   0.50 | 1: circle-bank-most=24.61[-5,15] 
      level: roll rate sd 29.4 deg/s, lowest speed 0.793, bank mean -1.90..0.32 deg | circle: bank -9.2..24.6 off target, lowest speed 0.764
all terms together                 EasyStar  0/15 |   3.31   4.86 |   28.3   14.5 |  1.63  1.55 |  6.29  3.23 | 0.826 1.017 |  -2.56   1.84   4.91 |   5.15   0.76 | 0: 
      level: roll rate sd 5.1 deg/s, lowest speed 0.826, bank mean -1.55..1.58 deg | circle: bank -5.1..3.2 off target, lowest speed 0.875
all but the servo chain            50cm      1/15 |   3.22   3.91 |   29.7    9.2 |  1.51  1.53 |  4.67  2.40 | 0.828 1.043 |  -2.82   1.24  10.34 |   6.73   0.44 | 1: circle-bank-most=21.39[-5,15] 
      level: roll rate sd 28.6 deg/s, lowest speed 0.828, bank mean -1.80..1.76 deg | circle: bank -9.4..21.4 off target, lowest speed 0.781
all but the servo chain            EasyStar  0/15 |   3.60   4.66 |   28.9   14.2 |  1.59  1.56 |  6.38  3.44 | 0.854 1.023 |  -2.62   1.61   4.93 |   3.44   0.50 | 0: 
      level: roll rate sd 3.7 deg/s, lowest speed 0.854, bank mean -1.77..2.68 deg | circle: bank -4.1..2.7 off target, lowest speed 0.859
```

`out_combined2.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
all but the tube's scale           50cm      2/15 |   3.51   3.92 |   30.0   10.0 |  1.73  1.23 |  4.65  2.26 | 0.840 1.094 |  -2.93   1.78  12.15 |   8.88   0.52 | 2: stick-back-climbs=0.00[1,1] level-v-high=1.48[0.9,1.47] 
      level: roll rate sd 32.0 deg/s, lowest speed 0.840, bank mean -1.94..0.04 deg | circle: bank -9.7..8.1 off target, lowest speed 0.784
all but the tube's scale           EasyStar  0/15 |   3.19   4.77 |   27.7   14.0 |  1.75  1.27 |  6.21  3.32 | 0.890 1.066 |  -2.67   1.59   4.75 |   4.84   0.68 | 0: 
      level: roll rate sd 5.1 deg/s, lowest speed 0.890, bank mean -1.58..1.64 deg | circle: bank -5.1..3.5 off target, lowest speed 0.902
all but the inertial terms         50cm      0/15 |   3.49   1.39 |   18.2    6.9 |  1.57  1.39 |  3.61  2.33 | 0.786 1.031 |  -2.86   1.77   8.63 |   9.99   0.52 | 0: 
      level: roll rate sd 27.6 deg/s, lowest speed 0.786, bank mean -0.25..1.89 deg | circle: bank -7.0..9.3 off target, lowest speed 0.757
all but the inertial terms         EasyStar  1/15 |   3.84   2.11 |   19.3    9.1 |  1.60  1.79 |  4.18  2.78 | 0.792 1.022 |  -2.59   1.72  13.73 |   4.85   0.69 | 2: level-bank-left=-13.73[-13,5] level-bank-right=-7.22[-5,13] 
      level: roll rate sd 5.1 deg/s, lowest speed 0.792, bank mean -10.66..2.47 deg | circle: bank -3.3..4.7 off target, lowest speed 0.824
```

`out_combined3.txt`

```
case                               airframe  fail |  tiltL  tiltC |   yawL   yawC |  hErr  vErr | windL windC |  vLow vMean |   hLow  hHigh  bankL |    qSD elevSD | bands missed (flights failed/flown)
all but the hand's sway            50cm      1/15 |   2.54   3.98 |   28.3    9.9 |  1.57  1.56 |  4.20  2.37 | 0.791 1.044 |  -3.08   1.42  11.20 |   8.56   0.49 | 1: circle-bank-most=24.81[-5,15] 
      level: roll rate sd 29.2 deg/s, lowest speed 0.791, bank mean -1.35..0.18 deg | circle: bank -9.2..24.8 off target, lowest speed 0.764
all but the hand's sway            EasyStar  0/15 |   2.82   4.92 |   27.6   13.9 |  1.62  1.57 |  5.82  3.47 | 0.809 1.016 |  -2.57   1.83   4.36 |   5.04   0.75 | 0: 
      level: roll rate sd 5.2 deg/s, lowest speed 0.809, bank mean -1.30..0.61 deg | circle: bank -4.7..3.2 off target, lowest speed 0.872
all but static, GNSS and compass   50cm      0/15 |   2.99   3.24 |   10.6    4.7 |  1.26  1.62 |  2.57  2.06 | 0.769 1.023 |  -2.17   2.62   9.18 |   9.71   0.54 | 0: 
      level: roll rate sd 28.7 deg/s, lowest speed 0.769, bank mean -2.06..-0.57 deg | circle: bank -9.8..8.5 off target, lowest speed 0.741
all but static, GNSS and compass   EasyStar  0/15 |   3.43   3.51 |   10.6    5.1 |  1.01  1.56 |  3.21  2.81 | 0.809 1.016 |  -1.56   2.26   5.11 |   5.34   0.73 | 0: 
      level: roll rate sd 5.3 deg/s, lowest speed 0.809, bank mean -2.21..-1.14 deg | circle: bank -4.5..3.0 off target, lowest speed 0.846
```

### Hand calculations

Source: `calc_notes.py`. Items 11 and 14 evaluate the EasyStar at 10.5 m/s, not at the controller's cruise of 8.4 m/s; no finding uses those EasyStar lines.

```
python3 -I calc_notes.py > out_calc.txt
```

`out_calc.txt`

```
1. Inertial noise: what the estimator assumes against what the simulator supplies (per 200 Hz sample)
   throttle 0.0: simulator 0.05 m/s2 and 0.10 deg/s; estimator assumes 1.41 m/s2 and 2.43 deg/s: 28.3 and 24.3 times more
   throttle 0.3: simulator 0.20 m/s2 and 0.28 deg/s; estimator assumes 1.41 m/s2 and 2.43 deg/s: 7.1 and 8.7 times more
   throttle 1.0: simulator 0.55 m/s2 and 0.70 deg/s; estimator assumes 1.41 m/s2 and 2.43 deg/s: 2.6 and 3.5 times more
2. What the mean of five 1 kHz samples leaves of a vibration tone, and where it appears at 200 Hz
   100 Hz:  64.7 % left, seen at 100 Hz
   150 Hz:  31.2 % left, seen at  50 Hz
   190 Hz:   5.6 % left, seen at  10 Hz
   205 Hz:   2.6 % left, seen at   5 Hz
   250 Hz:  20.0 % left, seen at  50 Hz
   290 Hz:  25.0 % left, seen at  90 Hz
   310 Hz:  23.9 % left, seen at  90 Hz
   400 Hz:   0.0 % left, seen at   0 Hz
   450 Hz:  14.3 % left, seen at  50 Hz
3. Pure delay as phase at the 50 cm glider's roll oscillation (2.1 Hz, out_rollmode.txt)
   10 ms:  7.6 deg
   13 ms:  9.8 deg
   20 ms: 15.1 deg
   28 ms: 21.2 deg
   40 ms: 30.2 deg
   60 ms: 45.4 deg
4. From sensor sample to the start of servo motion
   flight computer computes                        0.50 ..  1.50 ms, mean  1.00
   waits for its 100 Hz frame                      0.00 .. 10.00 ms, mean  5.00
   26 bytes at 420 000 baud                        0.62 ..  0.62 ms, mean  0.62
   supervisor looks every 5 ms                     0.00 ..  5.00 ms, mean  2.50
   compare value loaded at the next 20 ms period   0.00 .. 20.00 ms, mean 10.00
   pulse ends, servo knows the value               1.00 ..  2.00 ms, mean  1.50
   real board, without the servo's own dead time:   2.12 .. 39.12 ms, mean 20.62
   simulator (out_timing.txt):                      5.00 .. 10.00 ms, mean  7.50
   the real chain is later by 13.1 ms in the mean and by up to 29.1 ms
5. Tubes of the airspeed sensor: 0.2 m of 1.5 mm tube
   volume 0.35 ml; sound needs 0.59 ms; volume against the tube's resistance 0.072 ms, against the chip's 0.36 ms
6. Field of the motor current at the compass (Earth's field 49 uT, of which 19 uT horizontal at 67 deg dip)
   3 A, 2 cm, single wire     :  30.0 uT = 0.61 of the field, heading off by up to 57.7 deg
   3 A, 5 cm, single wire     :  12.0 uT = 0.24 of the field, heading off by up to 32.3 deg
   3 A, 2 cm, pair 2 mm apart :   3.0 uT = 0.06 of the field, heading off by up to  9.0 deg
   3 A, 5 cm, pair 2 mm apart :   0.5 uT = 0.01 of the field, heading off by up to  1.4 deg
   6 A, 5 cm, pair 2 mm apart :   1.0 uT = 0.02 of the field, heading off by up to  2.9 deg
   simulator: 0.03 of the field along x at full throttle = 1.5 uT, heading off by up to 4.4 deg
7. Propeller suction: pressure step across the disc at 0.75 N of thrust
   100 mm propeller: 95 Pa, of which half is ahead of the disc at the disc
   65 mm propeller: 226 Pa, of which half is ahead of the disc at the disc
8. Static-pressure error as height: dh = Cp * V^2 / (2 g)
   Cp 0.2, 6.4 m/s: 0.42 m, and 0.13 m per m/s of speed change
   Cp 0.5, 6.4 m/s: 1.04 m, and 0.33 m per m/s of speed change
   Cp 0.2, 10.5 m/s: 1.12 m, and 0.21 m per m/s of speed change
   Cp 0.5, 10.5 m/s: 2.81 m, and 0.54 m per m/s of speed change
9. Share of the barometer in the height estimate (estimator.c lines 29 and 32)
   barometer 200 per second, GNSS height 0.4 per second: 99.8 % barometer
10. Chance that random frame loss alone reaches the supervisor's 0.5 s timeout (25 frames in a row)
   10 % lost: once in 2e+23 s
   30 % lost: once in 2.36e+11 s
   50 % lost: once in 6.71e+05 s
   70 % lost: once in 149 s
11. A sensor board mounted 2 degrees rolled: the turn that follows when the software holds its own level
   6.4 m/s: 3.1 deg/s, radius 120 m
   10.5 m/s: 1.9 deg/s, radius 322 m
12. Weather and warming as barometer drift
   1 hPa per hour = 0.028 Pa/s = 8.3 m per hour; 1 Pa/K over 10 K = 0.83 m
13. Battery: what the simulator may use against the sizing script
   50 cm: 3.7 Wh to the last joule in the simulator; sizing.py counts 2.96 Wh (USABLE_CHARGE 0.80)
   EasyStar: 24.4 Wh to the last joule in the simulator; sizing.py counts 19.52 Wh (USABLE_CHARGE 0.80)
   one lithium cell from 4.35 V full to 3.5 V under load: thrust at full throttle falls to about 0.65 (voltage squared)
14. Suction ahead of the propeller on its axis, from momentum theory (actuator disc): in flight
    T = 2 rho A (V + v) v gives the induced speed v at the disc; ahead of it v(x) = v (1 - x / sqrt(x^2 + R^2));
    pressure below ambient there = rho (V v(x) + v(x)^2 / 2)
    thrust at full throttle from the simulator's law, static thrust times (1 - V / V0): aircraft.c lines 38-40 and 70-72
   50 cm glider, 100 mm propeller, 0.38 N at 6.4 m/s: v = 2.28 m/s; 3 cm ahead 9.4 Pa; 5 cm ahead 5.5 Pa; 10 cm ahead 1.9 Pa; 15 cm ahead 0.9 Pa; dynamic pressure of the flight 25.1 Pa
   the same with the Ranger's 65 mm propeller, 0.38 N at 6.4 m/s: v = 4.35 m/s; 3 cm ahead 12.2 Pa; 5 cm ahead 5.8 Pa; 10 cm ahead 1.7 Pa; 15 cm ahead 0.8 Pa; dynamic pressure of the flight 25.1 Pa
   EasyStar, 178 mm propeller, 4.18 N at 10.5 m/s: v = 4.56 m/s; 3 cm ahead 45.8 Pa; 5 cm ahead 33.2 Pa; 10 cm ahead 15.6 Pa; 15 cm ahead 8.5 Pa; dynamic pressure of the flight 67.5 Pa
```

