# Specialist C: atmosphere, ground, hand launch

Airframes: "50 cm" = the 81 g, 0.5 m glider (trim 5.90 m/s, sink 0.855 m/s, stall 4.98 m/s, cruise 6.4 m/s); "EasyStar" = the 760 g, 1.37 m one (trim about 8 m/s, stall 6.59 m/s, cruise 8.4 m/s). W10 = mean wind at 10 m. "Repo" = the repository's own wind model. "MIL" = low-altitude Dryden gusts of MIL-F-8785C, constants taken from the opened JSBSim `FGWinds.cpp`. Section numbers (6.x) point into part 6 of `/work/realism-review/C/report.md`.

## 1. Verdict

- **Pilot practice: do not trust it for launch and landing.** Every throw is the same perfect throw, any touch below 35° of bank counts as a landing, and the air never rises. A pilot learns here that both moments are safe.
- **Software verification: trust the level-flight results, not the three "lands softly" results.** At 30 m the repo's gusts are harder on speed and on the estimator than MIL, and `autopilot_test` passes unchanged under four MIL variants. But D1 and D8 pass only in still air, D2's landing is a wing-tip strike for the EasyStar, and thermals and wind direction are untested.
- **Design numbers: unaffected.** No atmosphere or ground change moves a speed, sink or power figure by more than 2.5 %.

## 2. Findings

### C1
- **ID:** C1
- **Title:** The fallback glide (D1) is proven only in still air; in wind it ends in a dive
- **Class:** validation gap
- **Where:** `simulator/tests/flight_test.cpp`, `radio_loss_glides_down_in_a_turn()` (no `set_wind`, one seed); the supervisor's fallback outputs (rudder 1°, motor off).
- **Now:** calm air only. Passes with mean sink 0.90 m/s (50 cm) and 1.08 m/s (EasyStar).
- **Reality:** the owner means to fly in wind up to about 3 m/s (design documents), and gusts come with it.
- **Effect:** same scenario, repo wind model, unpatched library, 20 seeds. Landed out of 20 at W10 = 0/1/2/3/4 m/s: 50 cm 20/20/20/17/10, EasyStar 20/17/13/11/9. The EasyStar crashes are dives: sink at touch up to 8.9 m/s, and during the descent airspeed up to 17.6 m/s and bank up to 70°. Under MIL gusts, at 0/2/4 m/s: 50 cm 20/20/7, EasyStar 20/16/3. Also in calm: right after the switch the EasyStar reaches 48° of bank, 14.6 m/s and 7.2 m/s of sink, and from a start at 18 m it hits the ground 9 s later at 6.1 m/s of sink; from 60 m and 100 m it lands.
- **Evidence:** 6.9 (`fallback_wind.cpp`, `descent.cpp`). Patched and unpatched builds give identical counts at 0/2/4 m/s.
- **Touches:** D1. The dive itself is lateral and longitudinal dynamics (spiral stability, the transient at motor cut): for those specialists and for the supervisor specialist.
- **Change:** run this test over W10 = 0 to 4 m/s, at least 20 seeds, and start heights 15 to 100 m; decide D1 on the share landed. No new model parameter is needed.
- **Test:** the table of 6.9 with at least 19 of 20 landed at every wind inside the stated envelope and from every start height.
- **Effort:** S
- **Confidence:** high that the simulator says this (two gust models agree); medium that the real aircraft does, because it rests on spiral stability, which is not mine.

### C2
- **ID:** C2
- **Title:** The hands-off throw (D8) lands only in dead calm on an exactly symmetric path
- **Class:** validation gap (with a wrong magnitude: the throw speed)
- **Where:** `flight_test.cpp`, `hands_off_throw_lands()`; `simulator/src/flight.cpp`, `kLaunchSpeed = 7.5`.
- **Now:** calm, wings level. The 50 cm is thrown at 1.27 times its trim speed, zooms to 2.52 m, slows to 4.53 m/s (below its 4.98 m/s stall) and arrives nose first at 12° nose down and 1.62 m/s of sink. The limit is 2.0 m/s.
- **Reality:** no throw is level to 0.1°, and there is wind.
- **Effect:** 50 cm, calm: 0.1° of bank at release gives a crash (sink 2.48 m/s, bank 23°); so do 0.5° to 7°, while 0° and 10° land. In wind, landed out of 50 throws at W10 = 1/2/3/4 m/s: 50 cm 11/14/10/10 (repo), 7/4/3/4 (MIL); EasyStar 50/45/30/22 (repo), 50/34/7/2 (MIL). With a steady wind and no gusts at all the 50 cm's sink at touch is 1.62/1.80/1.97/2.12 m/s at 0/1/2/3 m/s: the wind profile alone fails it from 3 m/s. Thrown at 6.0 m/s instead, the 50 cm lands 100/70/50/27 % at 1/2/3/4 m/s, against 3/3/10/13 % at 7.5 m/s in the same 30 seeds.
- **Evidence:** 6.8 (`hands_off_wind.cpp` unpatched, `hands_off_models.cpp`, `launch_env.cpp tiny` and `trimspeed`). The share at 1 to 2 m/s moves between 3 % and 28 % with the gust realisation; it never reaches 30 %.
- **Touches:** D8, D13. The wing drop after the zoom depends on the stall model (aerodynamics specialist).
- **Change:** test D8 over W10 = 0 to 3 m/s, many seeds, and a spread of throws (speed ±1 m/s, bank ±5°, pitch ±5°). Set the throw speed per airframe near 1.0 to 1.1 times trim speed. Parameter source: throw speed and scatter are only guessed today; measurable from stage-3 logs (accelerometer during the throw) or video.
- **Test:** share landed at least 90 % over that spread, both airframes.
- **Effort:** S
- **Confidence:** high for the simulator; medium for the real glider.

### C3
- **ID:** C3
- **Title:** The air never rises: height hold and both pilotless descents meet thermals unprepared
- **Class:** missing effect
- **Where:** `flight.cpp`, `wind()` and `step_wind()`: vertical gust 0.08 × W10, zero mean, nothing at all in calm. The cockpit starts calm.
- **Now:** vertical gust 0.16 m/s (standard deviation) at W10 = 2 m/s, zero at W10 = 0.
- **Reality:** on a sunny light-wind day over grass the vertical gust is about 0.3 to 0.7 m/s between 2 and 100 m (heat flux 100 W/m², boundary layer 1000 m) and 0.67 to 0.86 m/s at 30 to 100 m for 200 W/m². Source: smooth-terrain unstable spectra as coded in the opened TurbSim `Spec_SMOOTH`; I used the neutral friction velocity, which slightly understates it. Thermal cores of 1 to 2.5 m/s over a radius of 37 to 46 m (Allen, "Updraft model for development of autonomous soaring UAVs", 2006; from memory, unverified). The 50 cm sinks at 0.855 m/s.
- **Effect:** (a) Height hold steers with throttle only and reaches zero throttle at about 0.8 m/s of rising air. In uniform lift of 1.0/1.5/2.0 m/s the 50 cm climbs to 8/46/85 m above target within 60 s and the EasyStar to 16/54/93 m (test limit 3.5 m). (b) Radio-loss circle (D2) inside a thermal of 1.5 m/s core and 40 m radius drifting with a 2 m/s wind: 2 of 3 50 cm flights are still airborne after 600 s, at 70 m and 128 m (start 30 m); with a 2.0 m/s core at 343 m and 372 m, and 1 of 3 EasyStar flights at 82 m. Fallback (D1): 1 of 3 50 cm flights still up, at 45 m (1.5 m/s) and 224 m (2.0 m/s). (c) A convective vertical gust of 0.55 m/s added at W10 = 2 m/s: height scatter 0.33 to 0.91–0.99 m, and 1 to 3 of 20 flights outside the level band.
- **Evidence:** 6.2, 6.7 (`holds_stats.cpp updraught=`, `convective=`; `descent.cpp thermal=`).
- **Touches:** D1, D2, D6, D13; the control specialist (no way to descend except cutting the motor).
- **Change:** add a convective part to the vertical gust (two day settings: heat flux, boundary-layer depth) and optional drifting thermals. Add a test: radio loss and fallback inside a thermal must be on the ground within a stated time, or the design needs a descent action. Parameter source: published spectra and thermal shape; the day settings are guessed per day.
- **Test:** `descent radio thermal=1.5 radius=40`: all flights down within 5 minutes.
- **Effort:** M
- **Confidence:** high for (a), it is arithmetic on the sink rate; medium for (b), three seeds and an uncertain thermal size near the ground.

### C4
- **ID:** C4
- **Title:** "Landed" accepts a wing-tip strike at 19° of bank, downwind, at 8 to 12 m/s
- **Class:** wrong magnitude
- **Where:** `flight.cpp`, `check_ground()`: gentle means sink below 2 m/s, airspeed below 10 m/s, bank below 35°, pitch above −25°; the same for 81 g and 760 g.
- **Now:** under D2 the EasyStar "lands" in 20 of 20 flights at W10 = 0, 2 and 4 m/s. In all 60 a wing tip touches first, at 19° of bank, ground speed 8.1 to 8.6 m/s (median) and up to 12.4 m/s; at 4 m/s half of them touch with a tailwind.
- **Reality:** from the five contact points a tip touches first above 9.3° of bank (EasyStar) and 18.7° (50 cm). At 8.6 m/s the EasyStar carries 28 J against 1.5 J for the 50 cm at 6 m/s. A tip strike at that speed turns the aircraft round its tip; how much breaks is a judgement, not a measurement.
- **Effect:** judged by "no tip first, ground speed below 10 m/s", D2 for the EasyStar goes from 20 of 20 landed to 0 of 20 at every wind, and so does its calm D1 descent (tip first at 15.9°, 8.8 m/s). The 50 cm under D2 touches at 17 to 18°, just inside its tip angle: belly first in calm and at 2 m/s, tip first in 5 of 20 at 4 m/s.
- **Evidence:** 6.9 (touchdown record in `patched/flight_patched.cpp`, `summarise_descent.py`).
- **Touches:** D1, D2, D8, D13.
- **Change:** record and show the first contact point, ground speed, drift angle and bank at touch; judge on ground speed; make the limits per airframe; report a tip strike as its own outcome. Parameter source: the recorded quantities need no parameter; damage limits are only guessed until stage-3 landings.
- **Test:** D2 reports the contact point and ground speed, and the owner decides whether tip first at 19° is acceptable.
- **Effort:** S
- **Confidence:** high on what the simulator does; medium on real damage.

### C5
- **ID:** C5
- **Title:** Wind always from the north with the nose into it: this hides that the estimator writes off the airspeed tube
- **Class:** missing effect
- **Where:** `flight.cpp`, `wind()` (direction fixed) and the fixed launch heading; `simulator/src/sensors.cpp:75` (the tube reads zero in a tailwind). It exposes `flight/src/estimator.c:279-282`: two seconds of rejected readings mark the tube failed for the rest of the flight.
- **Now:** in every test the tube faces the wind before the throw, so the estimator knows the wind exactly (−3.02 against −3.02 m/s at W10 = 4).
- **Reality:** a pilot switches on, carries and turns the glider; before the throw the tube sees wind from any side.
- **Effect:** wind from east or west at 4 m/s changes nothing. Thrown downwind, the estimator believes −0.45 m/s where the truth is +2.6 m/s; the tube is written off within 3 s of the throw in 1 of 20 flights at 3 m/s, 1 to 2 of 20 at 4 m/s and 14 of 20 at 6 m/s. In those flights true airspeed falls to 0.23 of cruise (50 cm) and 0.56 (EasyStar), bank reaches 137° and 55°. Carried 5 s tail to wind, then turned and thrown into the wind: tube lost in 2 of 20 at 4 m/s, and in 10 of 20 (50 cm) and 13 of 20 (EasyStar) at 6 m/s. In the two 50 cm flights at 4 m/s the glider then flies at up to 10.7 m/s while believing 8.5 m/s, sinks 18 to 22 m below its target height (limit 4.5 m) and banks to 23.5° (limit 13°); the EasyStar flies at 12.6 to 13.6 m/s while believing 8.5 to 8.7 m/s.
- **Evidence:** 6.10 (`tailwind.cpp`, `holds_stats.cpp from=`). The probe turns the wind, not the glider: the same for the tube, but the estimator's heading is not exercised by a real turn.
- **Touches:** D5, D6; the estimator specialist (the cure is in the estimator: do not judge the tube before the throw).
- **Change:** `set_wind(speed, from)`, a settable heading in the hand, and `autopilot_test` cases for four wind directions and for "carried tail to wind".
- **Test:** those cases keep the tube and stay inside the existing bands.
- **Effort:** S
- **Confidence:** high for the simulator.

### C6
- **ID:** C6
- **Title:** One gust time constant everywhere: too quick and too strong sideways aloft, harder on the software than the standard, no verdict changes
- **Class:** wrong magnitude
- **Where:** `flight.cpp`, `step_wind()`: time constant 2 s, standard deviation 0.20/0.20/0.08 × W10 (north, east, down).
- **Now:** measured 0.198 to 0.204 and 0.079 to 0.081 × W10; 1/e time 1.84 to 2.13 s, the same in the hand and at 30 m for both airframes. At cruise that is a gust 12.8 m long (50 cm) or 16.8 m (EasyStar).
- **Reality:** MIL at 2/10/30/60 m: horizontal 0.18/0.17/0.16/0.14 × W10, vertical 0.091 × W10; lengths 23/67/152/220 m horizontal and 3/10/30/60 m vertical, which at 6.4 m/s last 3.6/10.5/24/34 s and 0.5/1.6/4.7/9.4 s. Smooth-terrain neutral spectra (TurbSim `Spec_SMOOTH`): 0.162/0.124/0.095 × W10, so the repo is +24 %, +62 %, −16 %.
- **Effect:** level flight at 30 m, W10 = 4 m/s, 20 seeds, repo against MIL gusts uniform over the aircraft, 50 cm: speed scatter 0.52 against 0.34 m/s; lowest speed 0.79 against 0.90 of cruise (stall is 0.78); sideslip 2.7° against 0.75°; estimator attitude error 2.4° against 1.45°; estimator speed error 1.39 against 0.50 m/s; height scatter 0.61 against 0.66 m. The EasyStar shows the same pattern. `autopilot_test` passes with 0 failures under MIL in four variants. Near the ground the repo's horizontal gust is 2 to 5 times too quick and its vertical gust up to 4 times too slow.
- **Evidence:** 6.1 to 6.5 (`wind_stats.cpp`, `reference_table.py`, `holds_stats.cpp`, `patched/ap_test_patched.cpp`).
- **Touches:** D5, D6. One test weakness seen on the way: the lowest-speed band at 4 m/s is 0.61 of cruise, below the stall at 0.78, so a stalled glider would pass.
- **Change:** gust filters whose length and size follow height and airspeed (`step_wind_dryden()` in my patched copy, about 60 lines). Parameter source: published (MIL-F-8785C, MIL-HDBK-1797).
- **Test:** measured gust size and time scale at 2, 10, 30, 60 m within 10 % of the table in 6.2.
- **Effort:** M
- **Confidence:** high.

### C7
- **ID:** C7
- **Title:** No gust difference across the span: the EasyStar gets half or less of the standard roll disturbance
- **Class:** missing effect
- **Where:** `flight.cpp` passes one wind vector to `aircraft_step()`; `sim/src/aircraft.c`, `derivative()`, uses it for every panel.
- **Now:** none.
- **Reality:** MIL roll gust at 30 m, W10 = 2/4 m/s: 5.1/10.2 °/s (50 cm), 2.6/5.2 °/s (EasyStar); formula from memory, unverified. The form in JSBSim (Yeager 1998, opened as code) is about 1.3 times larger, and my own strip estimate from the inertial subrange 1.9 times larger.
- **Effect:** level flight, W10 = 4 m/s, 20 seeds, EasyStar bank scatter: 0.68° (repo), 1.40° (MIL with roll gust), 1.85° (JSBSim form); at 2 m/s 0.35°, 0.72°, 0.95°. For the 50 cm the totals match (2.04° against 2.13°) only because the repo's over-strong side gust rolls it through dihedral; adding the roll gust to the repo model gives 2.83°. One consequence: with the roll gust the EasyStar is more than 10° banked at take-over in 3 to 4 of 20 flights at 4 m/s, and the autopilot then holds that bank (targets −10° to −13°) and leaves the level band. The test's five seeds do not hit it.
- **Evidence:** 6.5, 6.6 (`holds_stats.cpp`, `roll_gust_check.py`).
- **Touches:** D6; the control specialist (the take-over rule that keeps any bank above 10°).
- **Change:** give the flight model a wind field: velocity plus gust rates, with the tail arm delay (`aircraft_step_field()` in `patched/aircraft_patched.c`, about 30 changed lines). Parameter source: published; the forms differ by a factor of about 2.
- **Test:** `holds_stats model=3 seeds=20`: no flight outside the bands.
- **Effort:** M
- **Confidence:** medium on size, high on direction.

### C8
- **ID:** C8
- **Title:** Every throw is the same perfect throw, and its speed is through the air, not over the ground
- **Class:** missing effect
- **Where:** `flight.cpp`, `launch()`: 0.3 s, `throw_velocity_ = wind() + R·(7.5, 0, 0)`, 3° nose up, wings level, no rotation.
- **Now:** release at 7.5 m/s airspeed whatever the wind. In a 4 m/s wind the arm supplies only 4.7 m/s.
- **Reality:** an arm gives speed over the ground, so airspeed at release grows with headwind, and throws scatter. The scatter is only guessed (±1 m/s, ±5° pitch, ±5 to 10° bank) until it is measured.
- **Effect:** hands off, calm. The EasyStar lands only for 6.5 to 9.0 m/s and −10° to +3° of pitch; it crashes at 6.0 m/s and below, at 10 m/s and above, at −20° and at +10° and above. The 50 cm lands for 4.5 to 8.0 m/s and crashes at 9 m/s, at +10° of pitch and at 5° of bank. With 7.5 m/s over the ground in a 4 to 6 m/s wind the release airspeed is 8.2 to 12.9 m/s and nearly all hands-off throws crash. The test's pilot, at 60 % motor, flies away from every throw from 4.0 m/s upward (below both stall speeds; the EasyStar dips to 0.33 m), from −20° to +45° of pitch and from up to 45° of bank.
- **Evidence:** 6.8 (`launch_env.cpp speed`, `pitch`, `roll`, `wind`).
- **Touches:** D8, D13.
- **Change:** throw speed over the ground; scatter in speed, pitch, bank, yaw and rotation drawn per launch; a "perfect throw" switch for regression tests. Parameter source: only guessed; measurable from stage-3 logs.
- **Test:** the launch envelope of 6.8 becomes a regression table.
- **Effort:** S
- **Confidence:** high for the simulator; low on the scatter numbers.

### C9
- **ID:** C9
- **Title:** Gusts start from zero when the flight is created, and the tests throw within a second
- **Class:** numerical
- **Where:** `flight.cpp`: the gust state starts at zero; `flight_test` throws 0.6 to 1 s later, `autopilot_test` 3.1 s later.
- **Now:** gust size at the throw is 67 %, 80 % and 98 % of its steady value after 0.6, 1 and 3.1 s (from the 2 s time constant).
- **Reality:** the air does not start still.
- **Effect:** hands-off throw, share landed with 1 s against 20 s in the hand: 50 cm at 3 and 4 m/s 20 %/20 % against 10 %/8 %; EasyStar at 4 m/s 44 % against 28 %. No effect today, because those tests run in calm.
- **Evidence:** 6.8 (`hands_off_wind.cpp 50 1` and `50 20`).
- **Touches:** D8 once wind is added to that test.
- **Change:** draw the first gust from its steady distribution. One line.
- **Test:** gust size in the first second equals the size after a minute, over many seeds.
- **Effort:** S
- **Confidence:** high.

## 3. Sound

- **Mean wind profile.** Logarithmic with roughness 0.03 m: 0.70 × W10 at 1.8 m, 1.19 × W10 at 30 m. That is the usual open-grass value (from memory, unverified); the 0.5 m floor changes nothing that matters.
- **Gust size along the wind and vertically.** +24 % and −16 % against smooth-terrain neutral spectra, +11 % to +27 % and −13 % against MIL up to 30 m: inside the 25 % band, or at its edge.
- **How wind enters the flight model.** An earth-fixed air velocity refreshed every millisecond, so shear and gust loads are of the right kind.
- **Height keeping under the autopilot.** Height scatter is 0.61 to 0.66 m at W10 = 4 m/s under all six gust variants: that part of D6 does not depend on the gust model.
- **`autopilot_test` as a whole.** 0 failures under four MIL variants and under repo gusts plus roll gust, with the test's own seeds.
- **The radio-loss circle itself (D2).** It comes down under control in wind up to 4 m/s under both gust models (20/20/19 and 20/20/18 for the 50 cm, 20/20/20 and 20/20/19 for the EasyStar, by the simulator's criterion). What is unsound is the judgement of the touchdown (C4) and the missing thermals (C3).
- **The probe harness.** With every option off, the patched build prints the same 745 lines as the unpatched `autopilot_test -v`.

## 4. Not worth modelling yet

- **Air density fixed at 1.225 kg/m³:** 0 to 30 °C gives 1.29 to 1.16, so ±2.5 % on every speed and on sink (arithmetic).
- **Ground effect:** sink at touch +1 % (50 cm, 0.855 to 0.863 m/s) and +2 % (EasyStar, 0.829 to 0.845 m/s), speed +0.3 to +0.5 % (6.11; my simple model, wing height guessed).
- **The tail meeting the gust later:** elevator activity 0.30° to 0.33°, height and speed scatter unchanged, bank scatter +0.2° (50 cm, 4 m/s).
- **Gust gradient that yaws the aircraft:** about +4 % on the yaw disturbance (estimate, not measured).
- **A lull or a wind shift:** mean wind halved, or turned 90°, within 5 s at 4 m/s: no flight outside the bands, every scatter within 10 % (10 seeds).
- **Wind from the side:** from east or west at 4 m/s, every scatter within 5 %. Direction matters only through the tube at launch (C5).
- **Vertical gusts near the ground:** median touchdown sink of the 50 cm in the D2 descents is 1.19 m/s (repo) against 1.11 m/s (MIL) at 2 m/s and 1.47 against 1.41 m/s at 4 m/s.
- **Sliding, bouncing, roll-out:** nothing downstream uses them; the touchdown record of C4 is enough.
- **Wake of trees and buildings:** not measured and site-dependent; no number.

## 5. Leads

- **L1, three independent first-order gusts, 2 s everywhere, 0.20/0.08 × W10, not frozen in space: confirmed** by measurement (6.1). Consequences in C6. Addition: they start from zero (C9).
- **L2, wind uniform over the aircraft: confirmed.** The missing roll disturbance is 5.1/10.2 °/s (50 cm) and 2.6/5.2 °/s (EasyStar) at W10 = 2/4 m/s and 30 m (6.6). It matters for the EasyStar (C7). The missing pitch disturbance from the tail arm is real but its measured effect is small (part 4).
- **L3, log profile, always from the north, no shifts, no thermals, no tree turbulence: confirmed, and split.** The profile is sound. "Always from the north" matters only through the tube before the throw (C5). Shifts and lulls are not worth modelling. Thermals are material (C3). Tree turbulence was not measured.
- **L4, density fixed: confirmed, not worth modelling** (±2.5 %).
- **L5, the prescribed throw: confirmed, with one correction.** The 7.5 m/s is through the air, so the arm speed falls as the wind rises (C8). Consequences in C2 and C8.
- **L6, flight ends at first touch, no ground effect, same thresholds for both: confirmed.** Ground effect is not worth modelling (at most 2 %). The thresholds and the use of airspeed instead of ground speed are material (C4).
