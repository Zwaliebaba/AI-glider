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
