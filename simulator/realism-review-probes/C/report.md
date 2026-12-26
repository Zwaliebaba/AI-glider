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
## 6. Probes

Everything is in `/work/realism-review/C/`. Nothing in `/work/AI-glider` or in
`/work/realism-review/build` was written (`git -C /work/AI-glider status --porcelain`
printed nothing at the end of the work). Every program ran single-threaded; no single run took more than 3 minutes.

### 6.0 How the probes are built

Two build lines. `sh build_unpatched.sh $PWD/x.cpp $PWD/x` is the command of shared.md: the probe against the
prebuilt, untouched libraries (the repository's own wind and ground). `sh patched/build.sh $PWD/x.cpp $PWD/x`
compiles my copies `patched/flight_patched.cpp` (copy of `simulator/src/flight.cpp`) and
`patched/aircraft_patched.c` (copy of `sim/src/aircraft.c`) and names their objects before the libraries, so the
linker takes my `Flight` and my `aircraft_step` and never pulls the library's.

What the patched copies add, all switched off by default (`struct Patch` in `patched/flight.h`):

| option | meaning |
|---|---|
| `wind_model` 0 | the repository's gusts, same code path, same random numbers |
| 1 | MIL-F-8785C low-altitude Dryden gusts u, v, w (scales and intensities follow height and airspeed), uniform over the aircraft |
| 2 | 1 + the tail meets the gust later by tail arm / airspeed (history buffer) |
| 3 | 2 + roll gust p_g, MIL-F-8785C form: sigma_p = sigma_w sqrt(0.8 (pi L_w / 4b)^(1/3) pi^2 / (8 b L_w)), time constant 4b / (pi V) (from memory, unverified against the standard) |
| 4 | 2 + roll gust in the form JSBSim uses (Yeager 1998): sigma_p = 1.9 sigma_w / sqrt(L_w b), time constant sqrt(L_w b) / (2.6 V) |
| `roll_gust_on_original` | repository gusts + the MIL roll gust |
| `wind_from_deg`, `shift_*`, `lull_*`, `tail_to_wind_until` | direction the wind comes from; a turn or a drop of the mean wind at a given time |
| `convective_sigma_w`, `convective_length` | an added first-order vertical gust of given size and length (frozen: time constant = length / airspeed) |
| `steady_updraught`, `thermal_w`, `thermal_radius` | uniform rising air; a thermal w0 exp(-r^2/R^2) that drifts with the wind |
| `launch_*` | throw speed (through the air or over the ground), pitch, bank, yaw, rates |
| `Touchdown` extended | which point touched first, airspeed, ground speed, bank, pitch, drift, wind along the track |
| `sim_patch_ground_effect` (aircraft) | wing induced angle and downwash at the tail scaled by (16h/b)^2 / (1 + (16h/b)^2) |

Validity of the harness: with the default `Patch` the patched build prints the same 745 lines as the unpatched
`autopilot_test -v`, byte for byte.

```
$ md5sum baseline_autopilot_test.txt patched_model0_autopilot_test.txt out/patched_model0_recheck.txt
c161b583caa8178e36d8bcfe06851448  baseline_autopilot_test.txt
c161b583caa8178e36d8bcfe06851448  patched_model0_autopilot_test.txt
c161b583caa8178e36d8bcfe06851448  out/patched_model0_recheck.txt
```

```
$ sh -c grep -c FAIL baseline_autopilot_test.txt; tail -1 baseline_autopilot_test.txt; tail -1 baseline_flight_test.txt; grep -n 'distance\|mean sink' baseline_flight_test.txt
0
0 failures
0 failures
4:  ok     distance, m                                    18.148  [8, 30]
19:  ok     mean sink, m/s                                  0.900  [0.5, 2]
24:  ok     distance, m                                    17.798  [8, 30]
39:  ok     mean sink, m/s                                  1.081  [0.5, 2]
```

### 6.1 Gust statistics of the repository (finding C6, lead L1)

`wind_stats.cpp` (unpatched library) writes the gust every 10 ms; `analyse_gust.py` gives the standard deviation,
the 1/e time and the integral time, and compares the spectrum with a first-order 2 s process.
Commands: `./wind_stats hand 2 1200 1 > out/gust_hand_w2.csv`, `./wind_stats hand 4 1200 1 > out/gust_hand_w4.csv`,
`./wind_stats fly 4 600 1 0 > out/gust_fly50_w4.csv`, `./wind_stats fly 4 600 1 1 > out/gust_flyES_w4.csv`,
then `python3 analyse_gust.py file W` for each (collected in `out/analyse_gust.txt`).

```
$ cat out/analyse_gust.txt
out/gust_hand_w4.csv: 300000 samples, 3000 s, mean height 1.8 m, mean airspeed 0.00 m/s
  gust_north sigma 0.791 m/s = 0.198 W   1/e time 1.90 s   integral time 2.00 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 3.9165/4.7076  0.08: 2.3539/2.4892  0.35: 0.2517/0.2460  1: 0.0325/0.0315  3: 0.0034/0.0035
  gust_east  sigma 0.791 m/s = 0.198 W   1/e time 2.05 s   integral time 2.00 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 4.4738/4.7062  0.08: 2.4887/2.4885  0.35: 0.2594/0.2459  1: 0.0313/0.0315  3: 0.0035/0.0035
  gust_down  sigma 0.318 m/s = 0.080 W   1/e time 1.84 s   integral time 1.95 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 0.7950/0.7611  0.08: 0.4122/0.4025  0.35: 0.0444/0.0398  1: 0.0047/0.0051  3: 0.0006/0.0006
out/gust_hand_w2.csv: 300000 samples, 3000 s, mean height 1.8 m, mean airspeed 0.00 m/s
  gust_north sigma 0.401 m/s = 0.200 W   1/e time 2.02 s   integral time 2.14 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 1.4471/1.2071  0.08: 0.6780/0.6383  0.35: 0.0687/0.0631  1: 0.0087/0.0081  3: 0.0009/0.0009
  gust_east  sigma 0.402 m/s = 0.201 W   1/e time 1.92 s   integral time 1.83 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 1.4884/1.2136  0.08: 0.6057/0.6417  0.35: 0.0709/0.0634  1: 0.0083/0.0081  3: 0.0009/0.0009
  gust_down  sigma 0.162 m/s = 0.081 W   1/e time 2.05 s   integral time 2.35 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 0.2268/0.1977  0.08: 0.0901/0.1045  0.35: 0.0096/0.0103  1: 0.0013/0.0013  3: 0.0001/0.0001
out/gust_fly50_w4.csv: 60000 samples, 600 s, mean height 30.1 m, mean airspeed 6.93 m/s
  gust_north sigma 0.806 m/s = 0.202 W   1/e time 2.02 s   integral time 2.36 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 5.0792/4.8890  0.08: 1.6475/2.5852  0.35: 0.2922/0.2555  1: 0.0316/0.0327  3: 0.0035/0.0037
  gust_east  sigma 0.792 m/s = 0.198 W   1/e time 2.13 s   integral time 1.92 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 4.8588/4.7238  0.08: 2.1892/2.4978  0.35: 0.2401/0.2469  1: 0.0311/0.0316  3: 0.0036/0.0035
  gust_down  sigma 0.316 m/s = 0.079 W   1/e time 1.89 s   integral time 2.20 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 0.5380/0.7492  0.08: 0.5033/0.3961  0.35: 0.0460/0.0391  1: 0.0058/0.0050  3: 0.0006/0.0006
out/gust_flyES_w4.csv: 60000 samples, 600 s, mean height 30.2 m, mean airspeed 8.92 m/s
  gust_north sigma 0.815 m/s = 0.204 W   1/e time 2.04 s   integral time 2.32 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 5.7421/5.0040  0.08: 1.8716/2.6459  0.35: 0.3048/0.2615  1: 0.0337/0.0335  3: 0.0035/0.0037
  gust_east  sigma 0.782 m/s = 0.195 W   1/e time 2.10 s   integral time 1.86 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 5.8266/4.5961  0.08: 2.3002/2.4303  0.35: 0.2432/0.2402  1: 0.0313/0.0307  3: 0.0038/0.0034
  gust_down  sigma 0.320 m/s = 0.080 W   1/e time 1.93 s   integral time 2.31 s
     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: 0.02: 0.6719/0.7717  0.08: 0.4578/0.4081  0.35: 0.0449/0.0403  1: 0.0055/0.0052  3: 0.0006/0.0006
```

### 6.2 Reference numbers: MIL-F-8785C low-altitude model, smooth-terrain spectra (findings C3, C6)

`reference_table.py` evaluates the MIL low-altitude formulas (constants as in the opened
`sources/jsbsim/FGWinds.cpp`) and integrates the smooth-terrain spectra as coded in the opened
`sources/turbsim/VelocitySpectra.f90` (`Spec_SMOOTH`, neutral and unstable).

```
$ cat out/reference_table.txt
A. Simulator (measured by wind_stats.cpp): sigma_u = sigma_v = 0.20 W, sigma_w = 0.08 W, time constant 2.0 s
   at every height and airspeed. Length the aircraft crosses in one time constant: 2 s x V.

B. MIL-F-8785C low altitude (h < 1000 ft): sigma_w = 0.1 W20, sigma_u = sigma_v = sigma_w/(0.177+0.000823h)^0.4,
   L_w = h, L_u = L_v = h/(0.177+0.000823h)^1.2 (h in ft, not below 10 ft); time constants L/V
   height   sigma_u/W10 sigma_w/W10   L_u     L_w    L_u/V  L_w/V at 6.4 m/s   L_u/V  L_w/V at 8.4 m/s   sim 2 s x V: 12.8 / 16.8 m
       1 m   0.180       0.091        23.1    3.0     3.6   0.48 s              2.7   0.36 s
       2 m   0.180       0.091        23.1    3.0     3.6   0.48 s              2.7   0.36 s
       5 m   0.178       0.091        36.6    5.0     5.7   0.78 s              4.4   0.60 s
      10 m   0.173       0.091        67.4   10.0    10.5   1.56 s              8.0   1.19 s
      20 m   0.164       0.091       116.1   20.0    18.1   3.12 s             13.8   2.38 s
      30 m   0.157       0.091       152.5   30.0    23.8   4.69 s             18.2   3.57 s
      60 m   0.141       0.091       219.7   60.0    34.3   9.37 s             26.2   7.14 s
     110 m   0.123       0.091       269.4  110.0    42.1  17.19 s             32.1  13.10 s
   (W20/W10 = 0.9148 with the simulator's own logarithmic profile, z0 = 0.03 m)

C. Flat homogeneous terrain, measured spectra (Risoe smooth-terrain model), u* from the same logarithmic profile
   'slow' = share of the variance in fluctuations longer than 20 s as the glider meets them at 6.4 m/s; 'peak' = their period at the peak of n S(n)
   case                               z     sigma_u  sigma_v  sigma_w m/s  | per W10: u     v     w    | sim: 0.20 0.20 0.08 | w: slow  peak  | u: slow  peak
   neutral, W10 = 2                    2 m   0.324    0.247    0.190       |  0.162 0.123 0.095  |  sim 0.40 0.40 0.16 |   3%    0.9 s |  20%    6.9 s
   neutral, W10 = 2                   10 m   0.324    0.247    0.190       |  0.162 0.124 0.095  |  sim 0.40 0.40 0.16 |  14%    4.5 s |  58%   34.7 s
   neutral, W10 = 2                   30 m   0.324    0.247    0.190       |  0.162 0.124 0.095  |  sim 0.40 0.40 0.16 |  34%   13.4 s |  79%  104.1 s
   neutral, W10 = 2                   60 m   0.324    0.247    0.190       |  0.162 0.124 0.095  |  sim 0.40 0.40 0.16 |  52%   26.7 s |  87%  208.1 s
   neutral, W10 = 2                  100 m   0.324    0.247    0.190       |  0.162 0.124 0.095  |  sim 0.40 0.40 0.16 |  64%   44.5 s |  90%  346.8 s
   neutral, W10 = 4                    2 m   0.647    0.494    0.380       |  0.162 0.123 0.095  |  sim 0.80 0.80 0.32 |   3%    0.9 s |  20%    6.9 s
   neutral, W10 = 4                   10 m   0.648    0.494    0.380       |  0.162 0.124 0.095  |  sim 0.80 0.80 0.32 |  14%    4.5 s |  58%   34.7 s
   neutral, W10 = 4                   30 m   0.648    0.494    0.380       |  0.162 0.124 0.095  |  sim 0.80 0.80 0.32 |  34%   13.4 s |  79%  104.1 s
   neutral, W10 = 4                   60 m   0.648    0.494    0.380       |  0.162 0.124 0.095  |  sim 0.80 0.80 0.32 |  52%   26.7 s |  87%  208.1 s
   neutral, W10 = 4                  100 m   0.648    0.494    0.380       |  0.162 0.124 0.095  |  sim 0.80 0.80 0.32 |  64%   44.6 s |  90%  346.8 s
   neutral, W10 = 6                    2 m   0.971    0.740    0.569       |  0.162 0.123 0.095  |  sim 1.20 1.20 0.48 |   3%    0.9 s |  20%    6.9 s
   neutral, W10 = 6                   10 m   0.971    0.741    0.570       |  0.162 0.123 0.095  |  sim 1.20 1.20 0.48 |  14%    4.5 s |  58%   34.7 s
   neutral, W10 = 6                   30 m   0.971    0.741    0.570       |  0.162 0.124 0.095  |  sim 1.20 1.20 0.48 |  34%   13.4 s |  79%  104.1 s
   neutral, W10 = 6                   60 m   0.971    0.741    0.570       |  0.162 0.124 0.095  |  sim 1.20 1.20 0.48 |  52%   26.7 s |  87%  208.1 s
   neutral, W10 = 6                  100 m   0.971    0.741    0.570       |  0.162 0.124 0.095  |  sim 1.20 1.20 0.48 |  64%   44.6 s |  90%  346.9 s
   sunny, H = 100 W/m2, W10 = 2        2 m   0.869    0.905    0.299       |  0.434 0.452 0.150  |  sim 0.40 0.40 0.16 |  15%    1.7 s |  79%  192.2 s L =   -2.3 m, w* = 1.41
   sunny, H = 100 W/m2, W10 = 2       10 m   0.864    0.904    0.426       |  0.432 0.452 0.213  |  sim 0.40 0.40 0.16 |  35%   10.9 s |  83%  186.3 s
   sunny, H = 100 W/m2, W10 = 2       30 m   0.856    0.902    0.542       |  0.428 0.451 0.271  |  sim 0.40 0.40 0.16 |  55%   29.9 s |  85%  188.6 s
   sunny, H = 100 W/m2, W10 = 2       60 m   0.848    0.900    0.624       |  0.424 0.450 0.312  |  sim 0.40 0.40 0.16 |  67%   51.9 s |  85%  192.3 s
   sunny, H = 100 W/m2, W10 = 2      100 m   0.840    0.897    0.687       |  0.420 0.448 0.343  |  sim 0.40 0.40 0.16 |  73%   75.1 s |  86%  194.6 s
   sunny, H = 200 W/m2, W10 = 2        2 m   1.071    1.127    0.355       |  0.535 0.564 0.177  |  sim 0.40 0.40 0.16 |  16%    2.1 s |  81%  193.9 s L =   -1.2 m, w* = 1.78
   sunny, H = 200 W/m2, W10 = 2       10 m   1.067    1.127    0.522       |  0.534 0.563 0.261  |  sim 0.40 0.40 0.16 |  36%   11.6 s |  84%  190.1 s
   sunny, H = 200 W/m2, W10 = 2       30 m   1.060    1.125    0.672       |  0.530 0.563 0.336  |  sim 0.40 0.40 0.16 |  56%   30.8 s |  85%  191.5 s
   sunny, H = 200 W/m2, W10 = 2       60 m   1.054    1.123    0.777       |  0.527 0.561 0.389  |  sim 0.40 0.40 0.16 |  67%   52.8 s |  86%  193.9 s
   sunny, H = 200 W/m2, W10 = 2      100 m   1.048    1.120    0.857       |  0.524 0.560 0.429  |  sim 0.40 0.40 0.16 |  73%   76.0 s |  86%  195.3 s
   sunny, H = 200 W/m2, W10 = 4        2 m   1.188    1.192    0.456       |  0.297 0.298 0.114  |  sim 0.80 0.80 0.32 |  11%    1.0 s |  70%  185.3 s L =   -9.3 m, w* = 1.78
   sunny, H = 200 W/m2, W10 = 4       10 m   1.175    1.190    0.594       |  0.294 0.298 0.149  |  sim 0.80 0.80 0.32 |  30%    8.4 s |  79%  170.4 s
   sunny, H = 200 W/m2, W10 = 4       30 m   1.151    1.184    0.728       |  0.288 0.296 0.182  |  sim 0.80 0.80 0.32 |  52%   26.7 s |  83%  177.5 s
   sunny, H = 200 W/m2, W10 = 4       60 m   1.125    1.176    0.823       |  0.281 0.294 0.206  |  sim 0.80 0.80 0.32 |  65%   48.5 s |  85%  186.5 s
   sunny, H = 200 W/m2, W10 = 4      100 m   1.103    1.166    0.896       |  0.276 0.292 0.224  |  sim 0.80 0.80 0.32 |  72%   71.6 s |  85%  191.7 s
   sunny, H = 100 W/m2, W10 = 1        2 m   0.829    0.883    0.263       |  0.829 0.883 0.263  |  sim 0.20 0.20 0.08 |  18%    2.5 s |  84%  195.5 s L =   -0.3 m, w* = 1.41
   sunny, H = 100 W/m2, W10 = 1       10 m   0.828    0.883    0.401       |  0.828 0.883 0.401  |  sim 0.20 0.20 0.08 |  38%   12.3 s |  85%  194.0 s
   sunny, H = 100 W/m2, W10 = 1       30 m   0.826    0.883    0.524       |  0.826 0.883 0.524  |  sim 0.20 0.20 0.08 |  57%   31.6 s |  86%  194.6 s
   sunny, H = 100 W/m2, W10 = 1       60 m   0.824    0.882    0.609       |  0.824 0.882 0.609  |  sim 0.20 0.20 0.08 |  68%   53.7 s |  86%  195.5 s
   sunny, H = 100 W/m2, W10 = 1      100 m   0.822    0.882    0.674       |  0.822 0.882 0.674  |  sim 0.20 0.20 0.08 |  74%   77.0 s |  86%  196.1 s

D. The simulator's first-order process with 2 s: share of the variance longer than 20 s = (2/pi) atan(2 pi (1/20) 2) = 36%; peak of n S(n) at a period of 2 pi 2 = 12.6 s
```

### 6.3 The Dryden implementation does what it says

`dryden_check.cpp` + `analyse_dryden.py`: `./dryden_check 3 4 600 1 0 30 > out/dryden_50_w4_h30.csv`,
`./dryden_check 3 4 600 1 1 30 > out/dryden_ES_w4_h30.csv`.

```
$ python3 analyse_dryden.py out/dryden_50_w4_h30.csv 0.5
out/dryden_50_w4_h30.csv: 1200 s, height 30.4 m, speed through the mean air 6.88 m/s
  asked: sigma_u = sigma_v = 0.628, sigma_w = 0.366 m/s, L_u = L_v = 153.8 m, L_w = 30.4 m, L_u/V = 22.3 s, L_w/V = 4.42 s
  gust_north measured sigma 0.672 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 19.34/17.74  0.03: 2.638/2.475  0.1: 0.1393/0.1799  0.3: 0.01983/0.01994  1: 0.001749/0.001791  3: 0.0001822/0.0001988
  gust_east  measured sigma 0.603 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 13.71/16.7  0.03: 2.666/3.512  0.1: 0.2471/0.2689  0.3: 0.03166/0.02989  1: 0.002635/0.002686  3: 0.0002867/0.0002982
  gust_down  measured sigma 0.368 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 1.183/1.231  0.03: 1.243/1.28  0.1: 0.3438/0.3748  0.3: 0.04964/0.05004  1: 0.00467/0.004598  3: 0.0005346/0.0005115
  p_gust     measured sigma 0.177 rad/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 0.007313/0.01166  0.03: 0.01118/0.01165  0.1: 0.01238/0.01161  0.3: 0.01253/0.01129  1: 0.008642/0.008607  3: 0.002853/0.002852
  roll gust asked (MIL form): sigma_p = 0.178 rad/s = 10.2 deg/s, time constant 0.092 s
```

```
$ python3 analyse_dryden.py out/dryden_ES_w4_h30.csv 1.37
out/dryden_ES_w4_h30.csv: 1200 s, height 30.6 m, speed through the mean air 8.94 m/s
  asked: sigma_u = sigma_v = 0.628, sigma_w = 0.366 m/s, L_u = L_v = 154.3 m, L_w = 30.6 m, L_u/V = 17.2 s, L_w/V = 3.42 s
  gust_north measured sigma 0.664 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 18.34/16.75  0.03: 3.226/3.035  0.1: 0.1831/0.2318  0.3: 0.02652/0.02578  1: 0.002276/0.002316  3: 0.0002396/0.0002572
  gust_east  measured sigma 0.603 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 11.07/14.14  0.03: 3.277/4.167  0.1: 0.3305/0.3456  0.3: 0.04262/0.03864  1: 0.003462/0.003474  3: 0.0003762/0.0003857
  gust_down  measured sigma 0.367 m/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 0.9039/0.9391  0.03: 0.9211/1.019  0.1: 0.3997/0.4268  0.3: 0.06508/0.06361  1: 0.006108/0.005935  3: 0.0007029/0.0006612
  p_gust     measured sigma 0.090 rad/s; spectrum per Hz at f Hz [measured/analytic]: 0.01: 0.003756/0.00639  0.03: 0.006038/0.006384  0.1: 0.006345/0.00629  0.3: 0.005979/0.00559  1: 0.002492/0.002515  3: 0.0004422/0.0004386
  roll gust asked (MIL form): sigma_p = 0.091 rad/s = 5.2 deg/s, time constant 0.195 s
```

### 6.4 The whole autopilot_test under other gust models (finding C6, C7)

`patched/ap_test_patched.cpp` is `simulator/tests/autopilot_test.cpp` with `f.patch = g_patch;` after each of the
eight `Flight f(...)`. `./patched/ap_test_patched -v model=1 > out/ap_model1.txt` and so on for 2, 3, 4;
`./patched/ap_test_patched -v rollgust=1 > out/ap_model0_rollgust.txt`. Number of FAIL lines and last line of each:

```
$ sh -c for f in out/ap_model1.txt out/ap_model2.txt out/ap_model3.txt out/ap_model4.txt out/ap_model0_rollgust.txt; do echo "$f: $(grep -c FAIL $f) FAIL lines; last line: $(tail -1 $f)"; done
out/ap_model1.txt: 0 FAIL lines; last line: 0 failures
out/ap_model2.txt: 0 FAIL lines; last line: 0 failures
out/ap_model3.txt: 0 FAIL lines; last line: 0 failures
out/ap_model4.txt: 0 FAIL lines; last line: 0 failures
out/ap_model0_rollgust.txt: 0 FAIL lines; last line: 0 failures
```

### 6.5 The `holds` scenario with 20 seeds under each model (findings C6, C7)

`holds_stats.cpp` repeats `holds()` of `autopilot_test.cpp` (throw, climb to 30 m, autopilot, 15 s to settle, 60 s
level, circle) and writes the excursions instead of judging them. Commands: `./holds_stats model=0 seeds=20 >
out/holds_m0.csv`, the same with `model=1..4` and `model=0 rollgust=1` (`holds_m0roll.csv`);
`python3 compare_holds.py repo=out/holds_m0.csv Dryden=out/holds_m1.csv +tail=out/holds_m2.csv
+rollMIL=out/holds_m3.csv +rollYeager=out/holds_m4.csv repo+roll=out/holds_m0roll.csv > out/compare_holds.txt`.
Columns: standard deviations are means over the seeds; lowest, highest, largest are the worst over the seeds.

```
$ cat out/compare_holds.txt

50cm, wind 0 m/s, 20 seeds   (test limits: height -2.5/+2.5 m, speed 0.85..1.15 of cruise, bank +-5 deg, attitude error 4.0 deg, speed error 0.90 m/s; circle: bank +-5, height +-3.0, attitude 4.0)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39
  dryden     level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39
  +tail      level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39
  +rollMIL   level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39
  +rollYea   level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39
  repo+roll  level  0  circle  0  |     0.16       -0.88    0.65  |   0.03     0.97   1.04  |  0.06      1.2   |   1.28     0.24    0.85   3.35   |     0.02     |    0.01      0.05   0.012  |          0.1/  1.2       -1.30/ 1.24     0.39

50cm, wind 2 m/s, 20 seeds   (test limits: height -3.5/+3.5 m, speed 0.73..1.31 of cruise, bank +-9 deg, attitude error 5.0 deg, speed error 1.60 m/s; circle: bank +-10, height +-4.0, attitude 5.4)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.33       -1.50    1.19  |   0.26     0.89   1.22  |  1.05      4.9   |   1.54     0.76    0.86   3.25   |     1.42     |    1.16      0.23   0.062  |         -3.8/  4.6       -1.69/ 1.45     0.63
  dryden     level  0  circle  0  |     0.35       -1.34    1.15  |   0.18     0.94   1.15  |  0.29      2.0   |   1.35     0.33    0.88   3.25   |     0.38     |    0.29      0.18   0.062  |         -1.7/  2.1       -1.59/ 1.50     0.41
  +tail      level  0  circle  0  |     0.34       -1.33    1.13  |   0.17     0.95   1.15  |  0.40      2.4   |   1.34     0.33    0.88   3.25   |     0.45     |    0.36      0.20   0.062  |         -2.0/  2.3       -1.60/ 1.46     0.41
  +rollMIL   level  0  circle  0  |     0.34       -1.33    1.11  |   0.17     0.94   1.15  |  1.07      4.8   |   1.31     0.33    0.89   3.26   |     0.59     |    0.63      0.20   0.062  |         -3.8/  5.2       -1.64/ 1.45     0.41
  +rollYea   level  0  circle  0  |     0.34       -1.33    1.10  |   0.17     0.94   1.14  |  1.44      6.2   |   1.26     0.33    0.89   3.26   |     0.63     |    0.70      0.20   0.062  |         -5.6/  6.8       -1.66/ 1.45     0.40
  repo+roll  level  0  circle  0  |     0.33       -1.48    1.19  |   0.26     0.89   1.21  |  1.43      5.8   |   1.45     0.76    0.87   3.25   |     1.46     |    1.27      0.23   0.062  |         -5.3/  6.9       -1.70/ 1.41     0.58

50cm, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.61       -2.16    2.13  |   0.52     0.79   1.43  |  2.04      9.6   |   2.38     1.39    0.88   3.18   |     2.68     |    2.09      0.42   0.127  |         -8.9/  8.0       -2.38/ 2.25     1.22
  dryden     level  0  circle  0  |     0.66       -2.29    2.17  |   0.34     0.90   1.27  |  0.58      3.0   |   1.45     0.50    0.92   3.20   |     0.75     |    0.57      0.30   0.126  |         -3.4/  3.5       -2.60/ 2.24     0.66
  +tail      level  0  circle  0  |     0.64       -2.19    2.11  |   0.33     0.91   1.28  |  0.79      3.6   |   1.48     0.50    0.92   3.20   |     0.87     |    0.68      0.33   0.125  |         -3.7/  4.1       -2.57/ 2.20     0.66
  +rollMIL   level  0  circle  0  |     0.64       -2.17    2.04  |   0.33     0.89   1.28  |  2.13      9.4   |   1.33     0.49    0.92   3.21   |     1.13     |    1.18      0.33   0.126  |         -8.8/  8.1       -2.51/ 2.23     0.74
  +rollYea   level  0  circle  0  |     0.64       -2.16    2.05  |   0.33     0.89   1.28  |  2.84     12.2   |   1.17     0.49    0.92   3.21   |     1.18     |    1.29      0.33   0.126  |        -12.2/ 10.4       -2.48/ 2.25     0.75
  repo+roll  level  0  circle  0  |     0.61       -2.13    2.12  |   0.52     0.79   1.41  |  2.83     11.7   |   2.21     1.38    0.88   3.18   |     2.76     |    2.29      0.42   0.127  |        -12.0/ 10.8       -2.46/ 2.07     1.29

50cm, wind 6 m/s, 20 seeds   (test limits: height -5.5/+5.5 m, speed 0.49..1.63 of cruise, bank +-17 deg, attitude error 7.0 deg, speed error 3.00 m/s; circle: bank +-20, height +-6.0, attitude 8.2)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  1  |     0.92       -2.96    3.62  |   0.78     0.72   1.63  |  2.96     15.4   |   3.11     1.99    0.87   3.17   |     3.78     |    2.80      0.58   0.191  |        -14.5/ 30.0       -3.02/ 3.35     1.63
  dryden     level  1  circle  0  |     1.03       -2.89    6.08  |   0.49     0.87   1.41  |  0.86      4.0   |   1.58     0.70    0.92   3.20   |     1.08     |    0.78      0.38   0.192  |         -5.5/  4.9       -3.56/ 3.73     0.89
  +tail      level  1  circle  0  |     1.00       -2.82    5.86  |   0.47     0.84   1.42  |  1.17      4.8   |   1.59     0.76    0.92   3.20   |     1.24     |    0.93      0.42   0.191  |         -6.1/  5.9       -3.53/ 3.61     0.72
  +rollMIL   level  2  circle  0  |     1.00       -2.83    5.52  |   0.47     0.87   1.42  |  3.17     19.8   |   1.48     0.71    0.93   3.21   |     1.59     |    1.61      0.42   0.190  |        -13.2/ 13.4       -3.33/ 4.01     0.92
  +rollYea   level  4  circle  0  |     1.00       -2.89    5.40  |   0.48     0.87   1.42  |  4.22     26.2   |   1.46     0.69    0.94   3.21   |     1.66     |    1.75      0.43   0.191  |        -17.4/ 17.8       -3.41/ 4.23     0.95
  repo+roll  level  2  circle  1  |     0.93       -2.91    3.44  |   0.77     0.68   1.60  |  4.10     23.5   |   3.01     2.01    0.88   3.17   |     3.84     |    3.04      0.57   0.192  |        -22.3/ 15.9       -2.83/ 3.40     1.83

EasyStar, wind 0 m/s, 20 seeds   (test limits: height -2.5/+2.5 m, speed 0.85..1.15 of cruise, bank +-5 deg, attitude error 4.0 deg, speed error 0.90 m/s; circle: bank +-5, height +-3.0, attitude 4.0)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51
  dryden     level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51
  +tail      level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51
  +rollMIL   level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51
  +rollYea   level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51
  repo+roll  level  0  circle  0  |     0.15       -0.66    0.70  |   0.03     0.97   1.04  |  0.06      1.4   |   1.59     0.24    0.69   3.20   |     0.06     |    0.01      0.04   0.006  |         -0.1/  0.9       -1.28/ 0.98     0.51

EasyStar, wind 2 m/s, 20 seeds   (test limits: height -3.5/+3.5 m, speed 0.73..1.31 of cruise, bank +-9 deg, attitude error 5.0 deg, speed error 1.60 m/s; circle: bank +-10, height +-4.0, attitude 5.4)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.33       -1.38    1.31  |   0.27     0.90   1.18  |  0.35      2.2   |   1.63     0.80    0.69   3.18   |     1.15     |    0.23      0.24   0.037  |         -1.3/  1.7       -1.73/ 1.69     0.61
  dryden     level  0  circle  0  |     0.34       -1.37    1.28  |   0.17     0.96   1.13  |  0.14      1.6   |   1.60     0.38    0.69   3.20   |     0.38     |    0.06      0.14   0.031  |         -0.9/  1.4       -1.66/ 1.52     0.49
  +tail      level  0  circle  0  |     0.33       -1.35    1.28  |   0.16     0.96   1.12  |  0.17      1.6   |   1.58     0.38    0.69   3.20   |     0.43     |    0.06      0.19   0.031  |         -0.9/  1.4       -1.68/ 1.53     0.49
  +rollMIL   level  0  circle  0  |     0.33       -1.34    1.28  |   0.16     0.96   1.13  |  0.72      3.2   |   1.37     0.37    0.69   3.20   |     0.43     |    0.17      0.19   0.031  |         -2.6/  2.8       -1.69/ 1.55     0.47
  +rollYea   level  0  circle  0  |     0.33       -1.34    1.28  |   0.16     0.96   1.13  |  0.95      4.0   |   1.36     0.37    0.69   3.20   |     0.43     |    0.22      0.19   0.031  |         -3.4/  3.5       -1.69/ 1.56     0.46
  repo+roll  level  0  circle  0  |     0.33       -1.34    1.31  |   0.27     0.90   1.18  |  0.78      3.2   |   1.38     0.79    0.69   3.18   |     1.15     |    0.28      0.24   0.037  |         -2.9/  3.0       -1.77/ 1.72     0.62

EasyStar, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.61       -2.24    2.56  |   0.54     0.81   1.35  |  0.68      3.1   |   1.55     1.48    0.69   3.17   |     2.19     |    0.44      0.44   0.073  |         -3.2/  2.8       -2.18/ 2.58     1.40
  dryden     level  0  circle  0  |     0.63       -2.49    2.35  |   0.33     0.93   1.24  |  0.25      1.8   |   1.59     0.58    0.69   3.20   |     0.72     |    0.13      0.25   0.061  |         -1.8/  2.5       -2.44/ 2.28     0.63
  +tail      level  0  circle  0  |     0.62       -2.42    2.38  |   0.32     0.93   1.24  |  0.31      1.9   |   1.53     0.58    0.69   3.20   |     0.82     |    0.13      0.34   0.061  |         -2.0/  2.6       -2.47/ 2.27     0.61
  +rollMIL   level  3  circle  0  |     0.61       -1.94    2.40  |   0.32     0.93   1.24  |  1.40     16.7   |   1.23     0.58    0.69   3.18   |     0.88     |    0.32      0.34   0.061  |         -5.3/  5.9       -2.50/ 2.28     0.81
  +rollYea   level  4  circle  0  |     0.61       -2.16    2.39  |   0.32     0.93   1.27  |  1.85     21.3   |   1.22     0.54    0.69   3.21   |     0.94     |    0.41      0.34   0.060  |         -6.9/  7.3       -2.50/ 2.29     0.82
  repo+roll  level  2  circle  0  |     0.59       -2.17    2.58  |   0.54     0.82   1.35  |  1.52     16.2   |   1.82     1.46    0.68   3.17   |     2.21     |    0.54      0.44   0.072  |         -5.7/  5.7       -2.24/ 2.61     1.38

EasyStar, wind 6 m/s, 20 seeds   (test limits: height -5.5/+5.5 m, speed 0.49..1.63 of cruise, bank +-17 deg, attitude error 7.0 deg, speed error 3.00 m/s; circle: bank +-20, height +-6.0, attitude 8.2)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err
  repo       level  0  circle  0  |     0.96       -2.79    4.46  |   0.81     0.74   1.52  |  1.02      6.0   |   2.40     2.13    0.68   3.15   |     3.14     |    0.63      0.61   0.105  |         -5.7/ 16.7       -2.55/ 4.11     1.66
  dryden     level  0  circle  0  |     0.97       -2.72    4.69  |   0.47     0.91   1.34  |  0.36      2.0   |   1.45     0.79    0.69   3.20   |     1.04     |    0.19      0.34   0.088  |         -2.6/  3.8       -3.19/ 3.93     1.15
  +tail      level  0  circle  0  |     0.95       -2.66    4.65  |   0.45     0.92   1.34  |  0.45      2.2   |   1.33     0.78    0.69   3.20   |     1.19     |    0.19      0.46   0.088  |         -2.8/  3.8       -3.26/ 3.78     1.15
  +rollMIL   level  6  circle  0  |     0.95       -3.08    5.72  |   0.46     0.92   1.34  |  2.08     25.7   |   1.31     0.79    0.69   3.23   |     1.30     |    0.46      0.47   0.087  |         -7.9/  8.7       -3.35/ 3.27     0.96
  +rollYea   level 10  circle  1  |     0.90       -3.20    4.44  |   0.45     0.93   1.33  |  2.56     31.5   |   1.13     0.73    0.69   3.19   |     1.31     |    0.55      0.46   0.084  |        -10.4/ 10.7       -3.40/ 3.52     1.02
  repo+roll  level  5  circle  1  |     0.90       -2.86    4.32  |   0.81     0.75   1.53  |  2.24     25.1   |   2.55     2.04    0.68   3.19   |     3.15     |    0.76      0.64   0.103  |         -9.1/ 25.0       -3.20/ 3.98     1.92
```

Runs outside the level band under the MIL roll gust are banked take-overs (target bank not zero):

```
$ python3 -c 
import csv
for r in csv.DictReader(open('out/holds_m3_v2.csv')):
    if int(r['level_bad'])>0 or abs(float(r['l_bank_target']))>0.01:
        print(r['airframe'],'wind',r['wind'],'seed',r['seed'],'level_bad',r['level_bad'],'target bank',r['l_bank_target'],'bank low/high',r['l_bank_low'],r['l_bank_high'],'bank minus target low/high',r['l_dbank_low'],r['l_dbank_high'])

50cm wind 6 seed 8 level_bad 1 target bank 0.000 bank low/high -8.884 10.160 bank minus target low/high -8.884 10.160
50cm wind 6 seed 15 level_bad 1 target bank 10.998 bank low/high 0.110 19.788 bank minus target low/high -10.888 8.791
EasyStar wind 4 seed 11 level_bad 2 target bank -12.887 bank low/high -16.738 -9.898 bank minus target low/high -3.851 2.989
EasyStar wind 4 seed 14 level_bad 2 target bank -10.082 bank low/high -14.598 -6.575 bank minus target low/high -4.516 3.506
EasyStar wind 4 seed 19 level_bad 2 target bank -11.107 bank low/high -15.233 -7.214 bank minus target low/high -4.125 3.893
EasyStar wind 6 seed 5 level_bad 1 target bank -10.325 bank low/high -15.257 -6.117 bank minus target low/high -4.932 4.208
EasyStar wind 6 seed 8 level_bad 2 target bank -11.193 bank low/high -15.428 -5.342 bank minus target low/high -4.235 5.850
EasyStar wind 6 seed 11 level_bad 2 target bank -19.973 bank low/high -25.104 -14.525 bank minus target low/high -5.131 5.449
EasyStar wind 6 seed 12 level_bad 2 target bank 10.954 bank low/high 5.669 18.973 bank minus target low/high -5.285 8.019
EasyStar wind 6 seed 14 level_bad 2 target bank -14.361 bank low/high -20.967 -8.797 bank minus target low/high -6.606 5.565
EasyStar wind 6 seed 19 level_bad 2 target bank -19.303 bank low/high -25.684 -14.000 bank minus target low/high -6.381 5.303
```

### 6.6 Roll and pitch gust sizes (finding C7, lead L2)

`python3 roll_gust_check.py > out/roll_gust_check.txt`: the MIL roll-gust size against a strip-theory integral of
the inertial-subrange structure function over the span.

```
$ cat out/roll_gust_check.txt
I = Int Int |s-t|^(2/3) s t ds dt over the unit span = -0.01607
  W10   z     span   | sigma_p inertial subrange | sigma_p MIL-F-8785C | ratio | sigma_q (tail arm), deg/s
  2     10 m  0.500  |    13.9 deg/s             |     7.4 deg/s        | 1.88  |   20.5
  2     10 m  1.366  |     7.1 deg/s             |     3.8 deg/s        | 1.88  |   12.1
  2     30 m  0.500  |     9.6 deg/s             |     5.1 deg/s        | 1.88  |   14.2
  2     30 m  1.366  |     4.9 deg/s             |     2.6 deg/s        | 1.88  |    8.4
  4     10 m  0.500  |    27.7 deg/s             |    14.7 deg/s        | 1.88  |   40.9
  4     10 m  1.366  |    14.2 deg/s             |     7.5 deg/s        | 1.88  |   24.2
  4     30 m  0.500  |    19.2 deg/s             |    10.2 deg/s        | 1.88  |   28.4
  4     30 m  1.366  |     9.8 deg/s             |     5.2 deg/s        | 1.88  |   16.8
```

### 6.7 Rising air (finding C3)

Uniform rising air, calm, seed 1: `./holds_stats model=0 wind=0 seeds=1 updraught=X > out/holds_updraught_X.csv`.

```
$ python3 -c 
import csv
print('updraught  airframe  | level 60 s: highest above target, m | lowest/highest speed, share of cruise | throttle lowest..highest | circle: highest above target, m')
for u in ('0','0.5','0.8','1.0','1.2','1.5','2.0'):
    for r in csv.DictReader(open(f'out/holds_updraught_{u}.csv')):
        print(f"  {u:>4s}     {r['airframe']:8s} |  {float(r['l_h_high']):7.2f}  |  {float(r['l_v_low']):.2f} / {float(r['l_v_high']):.2f}  |  {float(r['l_thr_low']):.2f}..{float(r['l_thr_high']):.2f}  |  {float(r['c_h_high']):7.2f}")

updraught  airframe  | level 60 s: highest above target, m | lowest/highest speed, share of cruise | throttle lowest..highest | circle: highest above target, m
     0     50cm     |     0.61  |  0.97 / 0.98  |  0.27..0.33  |     1.24
     0     EasyStar |     0.70  |  0.97 / 0.99  |  0.14..0.17  |     0.98
   0.5     50cm     |     0.71  |  0.97 / 0.98  |  0.10..0.17  |     1.06
   0.5     EasyStar |     0.73  |  0.97 / 0.99  |  0.04..0.08  |     1.01
   0.8     50cm     |     0.75  |  0.96 / 0.99  |  0.01..0.07  |     1.02
   0.8     EasyStar |     3.16  |  0.98 / 0.98  |  0.00..0.01  |     1.01
   1.0     50cm     |     8.15  |  0.97 / 0.97  |  0.00..0.00  |     9.34
   1.0     EasyStar |    16.07  |  0.97 / 0.98  |  0.00..0.00  |    21.27
   1.2     50cm     |    23.27  |  0.96 / 0.97  |  0.00..0.00  |    38.66
   1.2     EasyStar |    31.31  |  0.97 / 0.98  |  0.00..0.00  |    50.55
   1.5     50cm     |    46.28  |  0.96 / 0.97  |  0.00..0.00  |    83.07
   1.5     EasyStar |    54.20  |  0.97 / 0.97  |  0.00..0.00  |    94.59
   2.0     50cm     |    85.42  |  0.94 / 0.95  |  0.00..0.00  |   158.26
   2.0     EasyStar |    92.65  |  0.96 / 0.96  |  0.00..0.00  |   168.42
```

Convective vertical gust added (sigma 0.55 m/s, length 32 m), W10 = 2 m/s, 20 seeds:
`./holds_stats model=0 convective=0.55 clength=32 wind=2 seeds=20 > out/holds_m0_conv055_w2.csv`, the same with `model=3`.

```
$ sh -c python3 compare_holds.py repo=out/holds_m0.csv MIL=out/holds_m3.csv repo+conv=out/holds_m0_conv055_w2.csv MIL+conv=out/holds_m3_conv055_w2.csv | grep -A6 'wind 2 m/s' | cut -c1-250
50cm, wind 2 m/s, 20 seeds   (test limits: height -3.5/+3.5 m, speed 0.73..1.31 of cruise, bank +-9 deg, attitude error 5.0 deg, speed error 1.60 m/s; circle: bank +-10, height +-4.0, attitude 5.4)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  repo       level  0  circle  0  |     0.33       -1.50    1.19  |   0.26     0.89   1.22  |  1.05      4.9   |   1.54     0.76    0.86   3.25   |     1.42     |    1.16      0.23   0.062  |         -3.8/  4.6       -1.69/ 1.45     0.63
  MIL        level  0  circle  0  |     0.34       -1.33    1.11  |   0.17     0.94   1.15  |  1.07      4.8   |   1.31     0.33    0.89   3.26   |     0.59     |    0.63      0.20   0.062  |         -3.8/  5.2       -1.64/ 1.45     0.41
  repo+conv  level  3  circle  1  |     0.99       -2.82    6.08  |   0.50     0.74   1.31  |  1.18     31.9   |   1.75     0.76    0.85   3.33   |     1.46     |    1.26      0.55   0.185  |         -7.7/ 25.1       -3.28/ 3.77     0.76
  MIL+conv   level  1  circle  2  |     0.92       -3.29    4.50  |   0.43     0.81   1.28  |  1.08      5.0   |   1.17     0.39    0.88   3.35   |     0.59     |    0.64      0.50   0.176  |         -7.6/ 15.4       -2.69/ 5.47     0.57

--
EasyStar, wind 2 m/s, 20 seeds   (test limits: height -3.5/+3.5 m, speed 0.73..1.31 of cruise, bank +-9 deg, attitude error 5.0 deg, speed error 1.60 m/s; circle: bank +-10, height +-4.0, attitude 5.4)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  repo       level  0  circle  0  |     0.33       -1.38    1.31  |   0.27     0.90   1.18  |  0.35      2.2   |   1.63     0.80    0.69   3.18   |     1.15     |    0.23      0.24   0.037  |         -1.3/  1.7       -1.73/ 1.69     0.61
  MIL        level  0  circle  0  |     0.33       -1.34    1.28  |   0.16     0.96   1.13  |  0.72      3.2   |   1.37     0.37    0.69   3.20   |     0.43     |    0.17      0.19   0.031  |         -2.6/  2.8       -1.69/ 1.55     0.47
  repo+conv  level  2  circle  1  |     0.91       -2.75    5.95  |   0.45     0.82   1.23  |  0.60     33.5   |   1.60     0.78    0.69   3.18   |     1.16     |    0.26      0.43   0.090  |         -2.8/  3.7       -3.20/ 5.26     0.74
  MIL+conv   level  1  circle  1  |     0.92       -2.98    3.83  |   0.41     0.88   1.19  |  0.73      3.1   |   1.41     0.40    0.69   3.20   |     0.43     |    0.17      0.47   0.088  |         -3.0/  3.7       -2.88/ 4.12     0.61

```

The two descents without a pilot inside a thermal (core w0, radius 40 m, centred on the glider when the radio is lost, drifting with the wind), W10 = 2 m/s, 3 seeds, 600 s limit:
`./descent radio model=0 thermal=W0 radius=40 wind=2 seeds=3`, `./descent fallback ...`

```
$ python3 show.py out/descent_radio_thermal1.0.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed     end  start_height   top   time  distance  height_at_end
    50cm     1  landed          30.4  30.8  107.1     117.4            0.0
    50cm     2  landed          29.6  30.1   86.0      22.2            0.0
    50cm     3  landed          29.7  30.1   85.2      53.5            0.0
EasyStar     1  landed          29.8  30.5   78.9      53.8            0.0
EasyStar     2  landed          29.6  30.5   71.4      59.4            0.0
EasyStar     3  landed          30.1  30.6   61.8      44.1            0.0
```

```
$ python3 show.py out/descent_radio_thermal1.5.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed     end  start_height    top   time  distance  height_at_end
    50cm     1  landed          30.5   39.1  169.7     258.6            0.0
    50cm     2  flying          29.3   70.0  600.0       0.0           70.0
    50cm     3  flying          29.7  128.4  600.0       0.0          128.4
EasyStar     1  landed          29.6   31.6  111.6     140.0            0.0
EasyStar     2  landed          29.6   31.7  144.1     185.2            0.0
EasyStar     3  landed          30.2   31.9  117.2     153.7            0.0
```

```
$ python3 show.py out/descent_radio_thermal2.0.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed     end  start_height    top   time  distance  height_at_end
    50cm     1  landed          30.4   57.2  291.4     547.3            0.0
    50cm     2  flying          29.7  342.8  600.0       0.0          342.8
    50cm     3  flying          29.7  371.6  600.0       0.0          371.6
EasyStar     1  landed          29.6   42.9  159.8     271.1            0.0
EasyStar     2  flying          29.6   81.9  600.0       0.0           81.2
EasyStar     3  landed          30.4   37.2  188.6     355.1            0.0
```

```
$ python3 show.py out/descent_fallback_thermal1.0.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed     end  start_height   top   time  distance  height_at_end
    50cm     1  landed          39.2  39.6   80.6     107.3            0.0
    50cm     2  landed          35.9  36.2  117.4     131.1            0.0
    50cm     3  landed          35.9  36.6  106.9     150.9            0.0
EasyStar     1  landed          71.1  74.2  119.0      87.6            0.0
EasyStar     2  landed          67.6  70.7  103.3      78.5            0.0
EasyStar     3  landed          67.5  71.4  126.2     119.7            0.0
```

```
$ python3 show.py out/descent_fallback_thermal1.5.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed      end  start_height   top   time  distance  height_at_end
    50cm     1   landed          41.6  43.8  102.6     158.9            0.0
    50cm     2   landed          38.3  40.6  239.4     466.6            0.0
    50cm     3   flying          38.5  58.4  600.0       0.0           44.5
EasyStar     1   landed          72.8  76.2  157.7     220.1            0.0
EasyStar     2   landed          69.4  72.6  208.2     346.2            0.0
EasyStar     3  crashed          69.3  73.3   66.0      55.6            0.0
```

```
$ python3 show.py out/descent_fallback_thermal2.0.csv scenario,wind,mode_ok,worst_bank,fastest,slowest,worst_sink,first_touch,touch_sink,touch_airspeed,touch_ground_speed,touch_roll,touch_pitch,touch_drift,touch_tailwind,mean_sink
airframe  seed     end  start_height    top   time  distance  height_at_end
    50cm     1  landed          44.0   48.0  127.3     213.0            0.0
    50cm     2  landed          40.8   73.8  421.4    1004.5            0.0
    50cm     3  flying          41.0  227.4  600.0       0.0          223.8
EasyStar     1  landed          74.6   78.9  116.1     106.0            0.0
EasyStar     2  landed          71.1   75.8  116.4      97.7            0.0
EasyStar     3  landed          71.1   76.2   87.6     148.2            0.0
```

### 6.8 The throw (findings C2, C8, lead L5)

`launch_env.cpp` (patched build, default = the repository's throw). `./launch_env speed > out/launch_speed.csv`,
likewise `pitch`, `roll`, `wind`, `downwind`, `tiny`, `trimspeed`. mode 0 = hands off, motor off (the scenario of
`flight_test`); mode 1 = hands off with 60 % motor; mode 2 = the test's pilot with 60 % motor.

```
$ sh -c python3 show.py out/launch_speed.csv sweep,wind,seed,over_ground,pitch_rate,height_3s_or_20s,time | cut -c1-200
airframe  mode  speed  pitch  roll      end  distance  release_airspeed  slowest    top  lowest_5s  worst_bank  highest_pitch  lowest_pitch  touch_sink  touch_ground_speed  touch_roll  touch_pitch  to
    50cm     0    3.0      3     0  CRASHED       3.1              2.99     2.98   1.83       0.11         0.0            3.1         -37.6        3.86                4.69         0.0        -37.3    
    50cm     0    4.0      3     0  CRASHED       5.4              3.98     3.94   1.83       0.09         0.0            3.2         -21.6        2.51                5.71        -0.0        -21.2    
    50cm     0    4.5      3     0   landed       7.3              4.48     4.38   1.84       0.05         0.0            3.3         -16.1        1.96                5.87        -0.0        -15.8    
    50cm     0    5.0      3     0   landed       9.4              4.97     4.73   1.85       0.05         0.0            3.5         -13.3        1.67                5.90        -0.0        -13.0    
    50cm     0    5.5      3     0   landed      11.4              5.47     4.98   1.86       0.05         0.0            3.8         -11.5        1.49                5.94         0.0        -11.2    
    50cm     0    6.0      3     0   landed      13.5              5.97     5.05   1.88       0.05         0.0            4.3         -11.0        1.43                5.96        -0.0        -10.7    
    50cm     0    6.5      3     0   landed      15.4              6.46     4.96   1.98       0.04         0.0            5.5         -11.7        1.48                6.02        -0.0        -11.1    
    50cm     0    7.0      3     0   landed      17.0              6.96     4.76   2.21       0.05         0.0            7.7         -13.1        1.57                6.17        -0.0        -11.8    
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53   2.52       0.04         0.0           10.4         -14.8        1.62                6.40         0.0        -12.1    
    50cm     0    8.0      3     0   landed      19.1              7.95     4.35   2.89       0.06         0.0           13.4         -16.5        1.54                6.69        -0.0        -11.1    
    50cm     0    9.0      3     0  CRASHED      18.4              8.94     4.02   3.68       0.09        18.3           19.8         -26.6        2.30                7.46        -6.7        -16.2    
    50cm     0   10.0      3     0   landed      35.3              9.94     3.66   4.52       0.08         0.1           26.4         -25.4        0.96                4.81         0.0         -5.6    
    50cm     0   12.0      3     0  CRASHED      38.1             11.92     2.79   6.34       0.20        19.1           40.0         -40.7        2.70                5.39       -11.7        -24.0    
    50cm     2    3.0      3     0  CRASHED       5.0              3.10     3.00   1.83       0.14        42.7            3.4         -18.0        2.34                7.49       -43.3        -11.1    
    50cm     2    4.0      3     0   flying       0.0              4.08     4.00  27.50       1.68         0.0           12.1           1.3        0.00                0.00         0.0          0.0    
    50cm     2    4.5      3     0   flying       0.0              4.57     4.50  27.76       1.82         0.0           12.1           3.0        0.00                0.00         0.0          0.0    
    50cm     2    5.0      3     0   flying       0.0              5.07     5.00  27.98       1.84         0.0           12.1           3.0        0.00                0.00         0.0          0.0    
    50cm     2    5.5      3     0   flying       0.0              5.56     5.50  28.21       1.84         0.0           12.1           3.0        0.00                0.00         0.0          0.0    
    50cm     2    6.0      3     0   flying       0.0              6.05     6.00  28.45       1.85         0.0           12.1           3.0        0.00                0.00         0.0          0.0    
    50cm     2    6.5      3     0   flying       0.0              6.54     6.50  28.68       1.85         0.0           12.2           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.0      3     0   flying       0.0              7.03     6.96  28.92       1.86         0.0           12.3           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3     0   flying       0.0              7.52     6.96  29.16       1.86         0.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    8.0      3     0   flying       0.0              8.01     6.96  29.40       1.86         0.0           13.0           3.0        0.00                0.00         0.0          0.0    
    50cm     2    9.0      3     0   flying       0.0              8.99     6.96  29.88       1.87         0.0           13.8           3.0        0.00                0.00         0.0          0.0    
    50cm     2   10.0      3     0   flying       0.0              9.97     6.96  30.36       1.88         0.0           14.5           3.0        0.00                0.00         0.0          0.0    
    50cm     2   12.0      3     0   flying       0.0             11.92     6.96  31.32       1.89         0.0           15.6           3.0        0.00                0.00         0.0          0.0    
EasyStar     0    3.0      3     0  CRASHED       2.6              2.99     2.99   1.83       0.23         0.0            3.0         -37.9        4.36                3.35        -0.0        -40.1    
EasyStar     0    4.0      3     0  CRASHED       3.7              3.99     3.98   1.83       0.20         0.0            3.0         -43.6        4.49                4.63        -0.0        -44.1    
EasyStar     0    4.5      3     0  CRASHED       4.2              4.49     4.47   1.84       0.22         0.0            3.0         -40.4        4.42                5.15         0.0        -40.9    
EasyStar     0    5.0      3     0  CRASHED       4.9              4.98     4.96   1.84       0.20         0.0            3.0         -36.4        4.27                5.70        -0.0        -36.6    
EasyStar     0    5.5      3     0  CRASHED       5.7              5.48     5.44   1.85       0.20         0.0            3.0         -31.1        3.98                6.29        -0.0        -31.3    
EasyStar     0    6.0      3     0  CRASHED       7.1              5.98     5.89   1.86       0.15         0.0            3.0         -24.9        3.47                6.91         0.0        -25.0    
EasyStar     0    6.5      3     0   landed      12.5              6.48     6.28   1.86       0.10         0.0            3.0         -12.3        1.95                7.31         0.0        -12.4    
EasyStar     0    7.0      3     0   landed      14.8              6.98     6.64   1.88       0.08         0.0            3.1         -10.9        1.77                7.52         0.0        -10.9    
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90   1.89       0.09         0.0            3.2          -9.7        1.62                7.67        -0.0         -9.7    
EasyStar     0    8.0      3     0   landed      21.3              7.97     7.04   1.94       0.07         0.0            3.3          -9.2        1.55                7.75        -0.0         -9.2    
EasyStar     0    9.0      3     0   landed      28.4              8.97     6.87   2.30       0.09         0.0            4.8         -10.3        1.71                7.91        -0.0        -10.3    
EasyStar     0   10.0      3     0  CRASHED      33.6              9.97     6.39   3.15       0.08         0.0            8.2         -12.9        2.07                8.30        -0.0        -12.7    
EasyStar     0   12.0      3     0  CRASHED      32.7             11.96     5.57   5.38       0.12         0.0           16.6         -26.7        3.90                9.69        -0.0        -22.3    
EasyStar     2    3.0      3     0  CRASHED       5.0              3.14     3.00   1.83       0.12         0.0            3.0         -21.5        3.02                8.84         0.0        -13.5    
EasyStar     2    4.0      3     0   flying       0.0              4.13     4.00  57.28       0.33         0.0           13.5         -15.1        0.00                0.00         0.0          0.0    
EasyStar     2    4.5      3     0   flying       0.0              4.62     4.50  57.71       0.73         0.0           13.5         -11.3        0.00                0.00         0.0          0.0    
EasyStar     2    5.0      3     0   flying       0.0              5.12     5.00  58.27       1.31         0.0           13.5          -4.6        0.00                0.00         0.0          0.0    
EasyStar     2    5.5      3     0   flying       0.0              5.61     5.50  58.87       1.80         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    6.0      3     0   flying       0.0              6.10     6.00  59.18       1.85         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    6.5      3     0   flying       0.0              6.60     6.50  59.50       1.85         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.0      3     0   flying       0.0              7.09     7.00  59.83       1.86         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3     0   flying       0.0              7.59     7.50  60.15       1.86         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    8.0      3     0   flying       0.0              8.08     8.00  60.48       1.86         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    9.0      3     0   flying       0.0              9.07     9.00  61.15       1.87         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2   10.0      3     0   flying       0.0             10.06    10.00  61.83       1.88         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2   12.0      3     0   flying       0.0             12.03    11.65  63.17       1.89         0.0           13.6           3.0        0.00                0.00         0.0          0.0    
```

```
$ sh -c python3 show.py out/launch_pitch.csv sweep,wind,seed,over_ground,pitch_rate,height_3s_or_20s,time | cut -c1-200
airframe  mode  speed  pitch  roll      end  distance  release_airspeed  slowest    top  lowest_5s  worst_bank  highest_pitch  lowest_pitch  touch_sink  touch_ground_speed  touch_roll  touch_pitch  to
    50cm     0    7.5    -20     0   landed      19.3              7.53     4.73   1.41       0.05         0.0            8.0         -20.0        1.11                4.80        -0.0         -7.5    
    50cm     0    7.5    -10     0   landed      19.4              7.50     4.94   1.60       0.07         0.0            5.7         -11.6        1.50                5.54         0.0        -11.6    
    50cm     0    7.5     -5     0   landed      19.1              7.48     4.88   1.79       0.05         0.0            6.3         -12.3        1.57                5.88         0.0        -12.1    
    50cm     0    7.5      0     0   landed      18.6              7.47     4.68   2.25       0.06         0.0            8.5         -13.6        1.62                6.20        -0.0        -12.2    
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53   2.52       0.04         0.0           10.4         -14.8        1.62                6.40         0.0        -12.1    
    50cm     0    7.5     10     0  CRASHED      14.9              7.43     4.22   3.08       0.04        16.9           15.9         -23.5        2.34                7.00        -6.8        -17.2    
    50cm     0    7.5     20     0   landed      14.6              7.40     3.74   3.71       0.06         0.4           25.1         -24.4        1.82                7.37         0.1        -12.7    
    50cm     0    7.5     30     0  CRASHED      11.4              7.37     3.13   4.24       0.07         0.0           35.0         -35.1        3.15                7.63        -0.0        -21.9    
    50cm     0    7.5     45     0  CRASHED       7.8              7.33     2.02   4.89       0.14         0.0           50.9         -53.1        5.41                7.04         0.0        -37.6    
    50cm     2    7.5    -20     0   flying       0.0              7.59     6.96  28.13       1.02         0.0           13.1         -20.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5    -10     0   flying       0.0              7.56     6.96  28.59       1.46         0.0           12.9         -10.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5     -5     0   flying       0.0              7.54     6.96  28.81       1.65         0.0           12.9          -5.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      0     0   flying       0.0              7.53     6.96  29.03       1.80         0.0           12.8           0.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3     0   flying       0.0              7.52     6.96  29.16       1.86         0.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5     10     0   flying       0.0              7.50     6.96  29.45       2.00         0.0           12.6          10.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5     20     0   flying       0.0              7.46     6.93  29.84       2.19         0.0           20.0          12.1        0.00                0.00         0.0          0.0    
    50cm     2    7.5     30     0   flying       0.0              7.43     6.69  30.19       2.36         0.0           30.0          11.8        0.00                0.00         0.0          0.0    
    50cm     2    7.5     45     0   flying       0.0              7.39     6.18  30.65       2.60         0.0           45.0          11.2        0.00                0.00         0.0          0.0    
EasyStar     0    7.5    -20     0  CRASHED       4.5              7.55     7.50   1.41       0.14         0.0          -19.4         -20.0        3.03                8.13         0.0        -19.4    
EasyStar     0    7.5    -10     0   landed       8.5              7.52     7.50   1.60       0.09         0.0           -9.8         -10.3        1.70                8.32        -0.0        -10.1    
EasyStar     0    7.5     -5     0   landed      12.5              7.50     7.50   1.70       0.06         0.0           -4.8          -7.3        1.29                8.08         0.0         -7.3    
EasyStar     0    7.5      0     0   landed      16.5              7.49     7.25   1.80       0.08         0.0            0.2          -8.0        1.39                7.76        -0.0         -8.0    
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90   1.89       0.09         0.0            3.2          -9.7        1.62                7.67        -0.0         -9.7    
EasyStar     0    7.5     10     0  CRASHED      16.7              7.45     6.00   2.48       0.12         0.0           10.2         -16.7        2.58                7.75        -0.0        -16.8    
EasyStar     0    7.5     20     0  CRASHED      11.9              7.42     5.26   3.25       0.20         0.0           20.2         -30.6        4.52                7.54        -0.0        -30.4    
EasyStar     0    7.5     30     0  CRASHED      10.2              7.39     4.38   3.90       0.28         0.0           30.2         -43.3        6.10                6.68         0.0        -42.6    
EasyStar     0    7.5     45     0  CRASHED       7.2              7.35     2.95   4.74       0.36         0.0           45.5         -66.6        8.06                4.01         0.0        -65.8    
EasyStar     2    7.5    -20     0   flying       0.0              7.66     7.50  58.95       0.43         0.0           13.5         -20.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5    -10     0   flying       0.0              7.63     7.50  59.49       1.15         0.0           13.5         -10.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5     -5     0   flying       0.0              7.61     7.50  59.75       1.48         0.0           13.5          -5.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      0     0   flying       0.0              7.60     7.50  60.01       1.77         0.0           13.5           0.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3     0   flying       0.0              7.59     7.50  60.15       1.86         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5     10     0   flying       0.0              7.56     7.50  60.49       2.00         0.0           13.5           9.4        0.00                0.00         0.0          0.0    
EasyStar     2    7.5     20     0   flying       0.0              7.53     7.50  60.91       2.19         0.0           20.0          10.9        0.00                0.00         0.0          0.0    
EasyStar     2    7.5     30     0   flying       0.0              7.50     7.50  61.28       2.36         0.0           30.0          10.9        0.00                0.00         0.0          0.0    
EasyStar     2    7.5     45     0   flying       0.0              7.46     7.04  61.69       2.60         0.0           45.0          10.5        0.00                0.00         0.0          0.0    
```

```
$ sh -c python3 show.py out/launch_roll.csv sweep,wind,seed,over_ground,pitch_rate,height_3s_or_20s,time | cut -c1-200
airframe  mode  speed  pitch  roll      end  distance  release_airspeed  slowest    top  lowest_5s  worst_bank  highest_pitch  lowest_pitch  touch_sink  touch_ground_speed  touch_roll  touch_pitch  to
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53   2.52       0.04         0.0           10.4         -14.8        1.62                6.40         0.0        -12.1    
    50cm     0    7.5      3     5  CRASHED      15.3              7.46     4.57   2.50       0.09        26.0           10.2         -22.0        2.55                6.59        12.0        -19.6    
    50cm     0    7.5      3    10   landed      18.0              7.46     4.68   2.44       0.07        10.0            9.5         -14.0        1.58                6.35         2.8        -11.7    
    50cm     0    7.5      3    20   landed      17.5              7.46     5.13   2.23       0.05        20.0            6.9         -11.9        1.40                6.30         5.8        -10.1    
    50cm     0    7.5      3    30   landed      16.5              7.46     5.78   1.99       0.06        30.0            4.8          -9.2        1.15                6.30         9.4         -7.8    
    50cm     0    7.5      3    45   landed      12.7              7.46     6.76   1.89       0.05        45.0            4.0         -10.1        1.19                6.97        19.0         -8.0    
    50cm     1    7.5      3     0   flying       0.0              7.52     4.95  34.86       1.86         0.0           29.4           3.0        0.00                0.00         0.0          0.0    
    50cm     1    7.5      3     5   flying       0.0              7.52     5.07  29.81       1.86        28.5           28.7           3.0        0.00                0.00         0.0          0.0    
    50cm     1    7.5      3    10   flying       0.0              7.52     5.36  28.24       1.86        28.9           26.8           3.0        0.00                0.00         0.0          0.0    
    50cm     1    7.5      3    20   flying       0.0              7.52     6.13  26.50       1.86        29.0           21.2           3.0        0.00                0.00         0.0          0.0    
    50cm     1    7.5      3    30   flying       0.0              7.52     6.85  25.22       1.86        30.0           15.6           3.0        0.00                0.00         0.0          0.0    
    50cm     1    7.5      3    45   flying       0.0              7.52     7.19  23.40       1.79        45.0           14.2          -0.5        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3     0   flying       0.0              7.52     6.96  29.16       1.86         0.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3     5   flying       0.0              7.52     6.96  29.15       1.86         5.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3    10   flying       0.0              7.52     6.96  29.14       1.86        10.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3    20   flying       0.0              7.52     6.96  29.07       1.86        20.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3    30   flying       0.0              7.52     6.96  28.96       1.86        30.0           12.7           3.0        0.00                0.00         0.0          0.0    
    50cm     2    7.5      3    45   flying       0.0              7.52     6.96  28.74       1.86        45.0           12.8           3.0        0.00                0.00         0.0          0.0    
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90   1.89       0.09         0.0            3.2          -9.7        1.62                7.67        -0.0         -9.7    
EasyStar     0    7.5      3     5   landed      17.5              7.48     6.93   1.89       0.08         5.0            3.2          -9.9        1.65                7.69         4.0         -9.9    
EasyStar     0    7.5      3    10   landed      16.6              7.48     6.99   1.89       0.07        10.0            3.1         -10.4        1.72                7.77         7.9        -10.4    
EasyStar     0    7.5      3    20  CRASHED      13.8              7.48     7.17   1.88       0.12        20.0            3.1         -12.2        2.01                7.93        15.9        -12.2    
EasyStar     0    7.5      3    30  CRASHED      11.2              7.48     7.29   1.88       0.23        30.0            3.1         -15.5        2.42                8.04        23.5        -15.7    
EasyStar     0    7.5      3    45  CRASHED       8.4              7.48     7.38   1.87       0.31        45.0            3.0         -21.4        3.17                8.01        32.5        -21.8    
EasyStar     1    7.5      3     0   flying       0.0              7.59     5.89  71.79       1.86         0.0           43.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     1    7.5      3     5   flying       0.0              7.59     7.32  26.96       1.86        54.9           38.6         -10.0        0.00                0.00         0.0          0.0    
EasyStar     1    7.5      3    10   flying       0.0              7.59     7.50  22.94       1.86        54.9           32.5         -10.0        0.00                0.00         0.0          0.0    
EasyStar     1    7.5      3    20   flying       0.0              7.59     7.50  18.34       1.86        53.9           22.8          -7.3        0.00                0.00         0.0          0.0    
EasyStar     1    7.5      3    30   flying       0.0              7.59     7.50  14.93       1.61        53.4           17.1          -6.1        0.00                0.00         0.0          0.0    
EasyStar     1    7.5      3    45  CRASHED      12.6              7.59     7.50   1.87       0.35        45.0            3.0         -12.1        2.29               12.53        38.2        -10.8    
EasyStar     2    7.5      3     0   flying       0.0              7.59     7.50  60.15       1.86         0.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3     5   flying       0.0              7.59     7.50  60.08       1.86         5.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3    10   flying       0.0              7.59     7.50  59.90       1.86        10.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3    20   flying       0.0              7.59     7.50  59.14       1.86        20.0           13.5           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3    30   flying       0.0              7.59     7.50  58.07       1.86        30.0           13.6           3.0        0.00                0.00         0.0          0.0    
EasyStar     2    7.5      3    45   flying       0.0              7.59     7.50  55.64       1.40        45.0           13.6           0.4        0.00                0.00         0.0          0.0    
```

```
$ sh -c python3 show.py out/launch_tiny.csv sweep,wind,seed,over_ground,pitch_rate,height_3s_or_20s,time | cut -c1-200
airframe  mode  speed  pitch  roll      end  distance  release_airspeed  slowest   top  lowest_5s  worst_bank  highest_pitch  lowest_pitch  touch_sink  touch_ground_speed  touch_roll  touch_pitch  tou
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53  2.52       0.04         0.0           10.4         -14.8        1.62                6.40         0.0        -12.1     
    50cm     0    7.5      3     0  CRASHED      15.6              7.46     4.53  2.52       0.06        23.4           10.4         -21.7        2.48                6.60        10.6        -19.0     
    50cm     0    7.5      3     0  CRASHED      15.5              7.46     4.53  2.52       0.08        24.0           10.4         -21.9        2.50                6.61        10.9        -19.2     
    50cm     0    7.5      3     1  CRASHED      15.4              7.46     4.53  2.52       0.06        24.5           10.4         -21.9        2.51                6.61        11.1        -19.3     
    50cm     0    7.5      3     2  CRASHED      15.3              7.46     4.54  2.52       0.09        25.2           10.4         -22.1        2.54                6.60        11.5        -19.5     
    50cm     0    7.5      3     3  CRASHED      15.3              7.46     4.55  2.51       0.08        25.6           10.3         -22.1        2.55                6.60        11.7        -19.6     
    50cm     0    7.5      3     5  CRASHED      15.3              7.46     4.57  2.50       0.09        26.0           10.2         -22.0        2.55                6.59        12.0        -19.6     
    50cm     0    7.5      3     7  CRASHED      15.4              7.46     4.60  2.48       0.09        25.1           10.0         -21.5        2.49                6.57        11.7        -19.2     
    50cm     0    7.5      3    10   landed      18.0              7.46     4.68  2.44       0.07        10.0            9.5         -14.0        1.58                6.35         2.8        -11.7     
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53  2.52       0.04         0.0           10.4         -14.8        1.62                6.40        -0.0        -12.1     
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53  2.52       0.04         0.0           10.4         -14.8        1.62                6.40        -0.0        -12.1     
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53  2.52       0.04         0.0           10.4         -14.8        1.62                6.40        -0.0        -12.1     
    50cm     0    7.5      3     0   landed      18.1              7.46     4.53  2.52       0.04         0.0           10.4         -14.8        1.62                6.40        -0.0        -12.1     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.0            3.2          -9.7        1.62                7.67        -0.0         -9.7     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.1            3.2          -9.7        1.62                7.67         0.1         -9.7     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.5            3.2          -9.7        1.62                7.67         0.4         -9.7     
EasyStar     0    7.5      3     1   landed      17.8              7.48     6.90  1.89       0.09         1.0            3.2          -9.7        1.62                7.67         0.8         -9.7     
EasyStar     0    7.5      3     2   landed      17.7              7.48     6.91  1.89       0.08         2.0            3.2          -9.7        1.62                7.67         1.6         -9.8     
EasyStar     0    7.5      3     3   landed      17.7              7.48     6.91  1.89       0.06         3.0            3.2          -9.8        1.63                7.68         2.4         -9.8     
EasyStar     0    7.5      3     5   landed      17.5              7.48     6.93  1.89       0.08         5.0            3.2          -9.9        1.65                7.69         4.0         -9.9     
EasyStar     0    7.5      3     7   landed      17.2              7.48     6.95  1.89       0.07         7.0            3.2         -10.0        1.67                7.72         5.5        -10.1     
EasyStar     0    7.5      3    10   landed      16.6              7.48     6.99  1.89       0.07        10.0            3.1         -10.4        1.72                7.77         7.9        -10.4     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.0            3.2          -9.7        1.62                7.67         0.0         -9.7     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.0            3.2          -9.7        1.62                7.67         0.0         -9.7     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.0            3.2          -9.7        1.62                7.67        -0.0         -9.7     
EasyStar     0    7.5      3     0   landed      17.8              7.48     6.90  1.89       0.09         0.0            3.2          -9.7        1.62                7.67         0.0         -9.7     
```

```
$ python3 -c 
import csv, collections
for name in ('wind','trimspeed','downwind'):
    g=collections.OrderedDict()
    for r in csv.DictReader(open(f'out/launch_{name}.csv')):
        g.setdefault((r['airframe'],r['wind'],r['mode'],r['speed'],r['over_ground']),[]).append(r)
    print(f'out/launch_{name}.csv   airframe wind mode speed over_ground | throws landed crashed flying | release airspeed min..max | touch sink median | worst bank max')
    for k,v in g.items():
        n=len(v); s=sorted(float(r['touch_sink']) for r in v); a=[float(r['release_airspeed']) for r in v]
        print('  ',*k,'|',n,sum(r['end'].lower()=='landed' for r in v),sum(r['end'].lower()=='crashed' for r in v),sum(r['end'].lower()=='flying' for r in v),'|',f'{min(a):.1f}..{max(a):.1f}','|',f'{s[n//2]:.2f}','|',f"{max(float(r['worst_bank']) for r in v):.1f}")

out/launch_wind.csv   airframe wind mode speed over_ground | throws landed crashed flying | release airspeed min..max | touch sink median | worst bank max
   50cm 0 0 7.5 0 | 5 5 0 0 | 7.5..7.5 | 1.62 | 0.0
   50cm 2 0 7.5 0 | 5 0 5 0 | 7.2..8.0 | 2.85 | 44.0
   50cm 4 0 7.5 0 | 5 0 5 0 | 7.0..8.5 | 4.53 | 59.4
   50cm 6 0 7.5 0 | 5 1 4 0 | 6.7..9.0 | 4.34 | 52.0
   50cm 0 0 7.5 1 | 5 5 0 0 | 7.5..7.5 | 1.62 | 0.0
   50cm 2 0 7.5 1 | 5 0 5 0 | 8.2..9.3 | 3.56 | 48.7
   50cm 4 0 7.5 1 | 5 0 5 0 | 9.0..11.1 | 3.79 | 42.9
   50cm 6 0 7.5 1 | 5 1 4 0 | 9.7..12.9 | 4.18 | 60.1
   EasyStar 0 0 7.5 0 | 5 5 0 0 | 7.5..7.5 | 1.62 | 0.0
   EasyStar 2 0 7.5 0 | 5 5 0 0 | 7.2..8.0 | 1.75 | 3.0
   EasyStar 4 0 7.5 0 | 5 2 3 0 | 7.0..8.5 | 3.24 | 32.7
   EasyStar 6 0 7.5 0 | 5 0 5 0 | 6.7..9.0 | 3.82 | 40.6
   EasyStar 0 0 7.5 1 | 5 5 0 0 | 7.5..7.5 | 1.62 | 0.0
   EasyStar 2 0 7.5 1 | 5 4 1 0 | 8.2..9.3 | 1.80 | 2.4
   EasyStar 4 0 7.5 1 | 5 1 4 0 | 9.0..11.1 | 5.01 | 44.0
   EasyStar 6 0 7.5 1 | 5 0 5 0 | 9.8..12.9 | 6.83 | 51.0
out/launch_trimspeed.csv   airframe wind mode speed over_ground | throws landed crashed flying | release airspeed min..max | touch sink median | worst bank max
   50cm 0 0 6.0 0 | 30 30 0 0 | 6.0..6.0 | 1.43 | 0.0
   50cm 1 0 6.0 0 | 30 30 0 0 | 5.8..6.2 | 1.56 | 3.0
   50cm 2 0 6.0 0 | 30 21 9 0 | 5.6..6.5 | 1.76 | 30.4
   50cm 3 0 6.0 0 | 30 15 15 0 | 5.5..6.7 | 2.03 | 37.3
   50cm 4 0 6.0 0 | 30 8 22 0 | 5.3..7.0 | 2.34 | 45.8
   50cm 0 0 7.5 0 | 30 30 0 0 | 7.5..7.5 | 1.62 | 0.0
   50cm 1 0 7.5 0 | 30 1 29 0 | 7.3..7.7 | 2.59 | 35.1
   50cm 2 0 7.5 0 | 30 1 29 0 | 7.1..8.0 | 2.85 | 44.0
   50cm 3 0 7.5 0 | 30 3 27 0 | 6.9..8.2 | 3.49 | 53.3
   50cm 4 0 7.5 0 | 30 4 26 0 | 6.8..8.5 | 3.82 | 59.4
   EasyStar 0 0 8.0 0 | 30 30 0 0 | 8.0..8.0 | 1.55 | 0.0
   EasyStar 1 0 8.0 0 | 30 30 0 0 | 7.8..8.2 | 1.63 | 1.4
   EasyStar 2 0 8.0 0 | 30 29 1 0 | 7.6..8.5 | 1.71 | 2.9
   EasyStar 3 0 8.0 0 | 30 17 13 0 | 7.5..8.7 | 1.98 | 24.9
   EasyStar 4 0 8.0 0 | 30 10 20 0 | 7.3..9.0 | 2.37 | 35.7
   EasyStar 0 0 7.5 0 | 30 30 0 0 | 7.5..7.5 | 1.62 | 0.0
   EasyStar 1 0 7.5 0 | 30 30 0 0 | 7.3..7.7 | 1.68 | 1.5
   EasyStar 2 0 7.5 0 | 30 28 2 0 | 7.1..8.0 | 1.77 | 3.0
   EasyStar 3 0 7.5 0 | 30 20 10 0 | 7.0..8.2 | 1.87 | 32.1
   EasyStar 4 0 7.5 0 | 30 12 18 0 | 6.8..8.5 | 2.26 | 33.3
out/launch_downwind.csv   airframe wind mode speed over_ground | throws landed crashed flying | release airspeed min..max | touch sink median | worst bank max
   50cm 0 0 7.5 1 | 1 1 0 0 | 7.5..7.5 | 1.62 | 0.0
   50cm 0 2 7.5 1 | 1 0 0 1 | 7.5..7.5 | 0.00 | 69.1
   50cm 2 0 7.5 1 | 1 1 0 0 | 6.7..6.7 | 1.63 | 3.7
   50cm 2 2 7.5 1 | 1 0 0 1 | 6.9..6.9 | 0.00 | 67.6
   50cm 4 0 7.5 1 | 1 1 0 0 | 6.0..6.0 | 1.22 | 10.2
   50cm 4 2 7.5 1 | 1 0 0 1 | 6.3..6.3 | 0.00 | 66.3
   EasyStar 0 0 7.5 1 | 1 1 0 0 | 7.5..7.5 | 1.62 | 0.0
   EasyStar 0 2 7.5 1 | 1 0 0 1 | 7.6..7.6 | 0.00 | 59.2
   EasyStar 2 0 7.5 1 | 1 1 0 0 | 6.7..6.7 | 1.51 | 1.1
   EasyStar 2 2 7.5 1 | 1 0 0 1 | 7.0..7.0 | 0.00 | 57.1
   EasyStar 4 0 7.5 1 | 1 0 1 0 | 6.0..6.0 | 3.16 | 23.3
   EasyStar 4 2 7.5 1 | 1 0 0 1 | 6.4..6.4 | 0.00 | 55.0
```

Decision D8 with the unpatched library: `./hands_off_wind 50 1 > out/hands_off_wind.csv` (1 s in the hand, as flight_test), `./hands_off_wind 50 20 > out/hands_off_wind_wait20.csv`, `./hands_off_wind 30 1.5`; `python3 summarise_hands_off.py file`.

```
$ cat out/hands_off_wind_summary.txt
airframe  wind  throws  landed  crashed  share landed   sink at touch: median  max    distance: min  median  max
50cm        0     50      50       0      100.0%           1.62   1.62           18.1   18.1   18.1
50cm        1     50      11      39       22.0%           2.71   3.79           11.5   13.6   16.8
50cm        2     50      14      36       28.0%           2.92   4.80            8.3   11.6   16.0
50cm        3     50      10      40       20.0%           3.41   5.58            5.6    9.4   15.4
50cm        4     50      10      40       20.0%           3.85   6.13            3.3    7.4   14.6
50cm        6     50       9      41       18.0%           3.90   7.82            1.1    3.7   21.3
EasyStar    0     50      50       0      100.0%           1.62   1.62           17.8   17.8   17.8
EasyStar    1     50      50       0      100.0%           1.68   1.87           13.9   16.0   18.9
EasyStar    2     50      45       5       90.0%           1.75   3.23           10.3   14.2   20.0
EasyStar    3     50      30      20       60.0%           1.87   3.91            6.1   12.2   21.5
EasyStar    4     50      22      28       44.0%           2.70   4.44            4.3   10.1   22.3
EasyStar    6     50       4      46        8.0%           3.60   6.23            2.0    6.1   15.8
```

```
$ cat out/hands_off_wind_wait20_summary.txt
airframe  wind  throws  landed  crashed  share landed   sink at touch: median  max    distance: min  median  max
50cm        0     50      50       0      100.0%           1.62   1.62           18.1   18.1   18.1
50cm        1     50      12      38       24.0%           2.69   3.71           11.9   13.3   17.3
50cm        2     50       9      41       18.0%           2.92   4.65            8.2   10.9   16.5
50cm        3     50       5      45       10.0%           3.21   5.14            5.2    8.7   15.8
50cm        4     50       4      46        8.0%           3.59   5.77            2.8    6.8   12.0
50cm        6     50       2      48        4.0%           3.93   6.84            0.8    4.2    9.9
EasyStar    0     50      50       0      100.0%           1.62   1.62           17.8   17.8   17.8
EasyStar    1     50      50       0      100.0%           1.72   1.89           12.6   15.6   19.1
EasyStar    2     50      44       6       88.0%           1.80   3.74            6.2   13.6   20.4
EasyStar    3     50      26      24       52.0%           1.96   4.10            3.9   11.3   21.2
EasyStar    4     50      14      36       28.0%           3.14   4.57            2.4    8.7   21.0
EasyStar    6     50       5      45       10.0%           3.79   5.51            0.8    5.4   19.2
```

```
$ python3 summarise_hands_off.py out/hands_off_wind_wait1p5_30seeds.csv
airframe  wind  throws  landed  crashed  share landed   sink at touch: median  max    distance: min  median  max
50cm        0     30      30       0      100.0%           1.62   1.62           18.1   18.1   18.1
50cm        1     30       1      29        3.3%           2.59   3.67           11.4   13.6   17.5
50cm        2     30       1      29        3.3%           2.85   4.64            8.6   11.0   16.8
50cm        3     30       3      27       10.0%           3.49   5.31            5.5    8.9   16.2
50cm        4     30       4      26       13.3%           3.82   5.74            3.4    6.8   14.9
50cm        6     30       3      27       10.0%           4.25   6.27            0.1    4.1   25.4
EasyStar    0     30      30       0      100.0%           1.62   1.62           17.8   17.8   17.8
EasyStar    1     30      30       0      100.0%           1.68   1.82           14.1   16.4   17.9
EasyStar    2     30      28       2       93.3%           1.76   2.04           10.9   15.0   18.2
EasyStar    3     30      20      10       66.7%           1.88   3.67            7.2   13.6   18.3
EasyStar    4     30      12      18       40.0%           2.25   4.07            5.0   10.9   17.4
EasyStar    6     30       5      25       16.7%           3.41   5.04            2.3    5.9   15.1
```

The same throw under three atmospheres (patched build): `./hands_off_models 50 1 > out/hands_off_models.csv`.

```
$ python3 -c 
import csv, collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('out/hands_off_models.csv')): g[(r['atmosphere'],r['airframe'],float(r['wind']))].append(r)
print('atmosphere airframe wind | throws landed | touch sink median max | |bank| at touch median max | pitch at touch median min | distance min max')
for k,v in sorted(g.items()):
    n=len(v); s=sorted(float(r['sink']) for r in v); b=sorted(abs(float(r['roll'])) for r in v); p=sorted(float(r['pitch']) for r in v); d=sorted(float(r['distance']) for r in v)
    print(f'{k[0]:7s} {k[1]:8s} {k[2]:3.0f}  |  {n:3d}  {sum(r["end"]=="landed" for r in v):3d}  |  {s[n//2]:5.2f} {s[-1]:5.2f}  |  {b[n//2]:5.1f} {b[-1]:5.1f}  |  {p[n//2]:6.1f} {p[0]:6.1f}  |  {d[0]:5.1f} {d[-1]:5.1f}')

atmosphere airframe wind | throws landed | touch sink median max | |bank| at touch median max | pitch at touch median min | distance min max
MIL     50cm       0  |   50   50  |   1.62  1.62  |    0.0   0.0  |   -12.1  -12.1  |   18.1  18.1
MIL     50cm       1  |   50    7  |   2.53  3.71  |   10.9  18.3  |   -19.9  -29.7  |   11.7  15.9
MIL     50cm       2  |   50    4  |   2.95  4.56  |   11.7  28.2  |   -22.7  -40.8  |    8.8  14.8
MIL     50cm       3  |   50    3  |   3.24  5.03  |   14.7  31.7  |   -26.7  -47.8  |    6.0  16.9
MIL     50cm       4  |   50    4  |   3.34  5.29  |   14.3  32.3  |   -28.3  -51.9  |    3.9  15.8
MIL     EasyStar   0  |   50   50  |   1.62  1.62  |    0.0   0.0  |    -9.7   -9.7  |   17.8  17.8
MIL     EasyStar   1  |   50   50  |   1.73  1.95  |    1.3   6.4  |   -10.3  -11.8  |   14.3  17.7
MIL     EasyStar   2  |   50   34  |   1.92  3.28  |    4.9  26.0  |   -11.3  -23.5  |    8.6  16.6
MIL     EasyStar   3  |   50    7  |   2.63  3.60  |   10.5  34.5  |   -17.1  -29.4  |    6.2  15.2
MIL     EasyStar   4  |   50    2  |   2.87  4.00  |   16.8  41.2  |   -19.6  -34.9  |    5.0  13.6
repo    50cm       0  |   50   50  |   1.62  1.62  |    0.0   0.0  |   -12.1  -12.1  |   18.1  18.1
repo    50cm       1  |   50   11  |   2.71  3.79  |   11.1  19.3  |   -21.1  -30.3  |   11.5  16.8
repo    50cm       2  |   50   14  |   2.92  4.80  |   10.6  24.7  |   -23.1  -40.2  |    8.3  16.0
repo    50cm       3  |   50   10  |   3.41  5.58  |   12.7  29.3  |   -27.3  -47.6  |    5.6  15.4
repo    50cm       4  |   50   10  |   3.85  6.13  |   12.0  29.6  |   -29.2  -54.8  |    3.3  14.6
repo    EasyStar   0  |   50   50  |   1.62  1.62  |    0.0   0.0  |    -9.7   -9.7  |   17.8  17.8
repo    EasyStar   1  |   50   50  |   1.68  1.87  |    0.2   0.7  |   -10.3  -12.3  |   13.9  18.9
repo    EasyStar   2  |   50   45  |   1.75  3.23  |    0.5  17.3  |   -10.9  -20.7  |   10.3  20.0
repo    EasyStar   3  |   50   30  |   1.87  3.91  |    0.8  36.6  |   -11.4  -29.1  |    6.1  21.5
repo    EasyStar   4  |   50   22  |   2.70  4.44  |   12.2  45.8  |   -15.0  -33.5  |    4.3  22.3
steady  50cm       0  |    1    1  |   1.62  1.62  |    0.0   0.0  |   -12.1  -12.1  |   18.1  18.1
steady  50cm       1  |    1    1  |   1.80  1.80  |    0.0   0.0  |   -13.8  -13.8  |   15.7  15.7
steady  50cm       2  |    1    1  |   1.97  1.97  |    0.0   0.0  |   -15.5  -15.5  |   13.2  13.2
steady  50cm       3  |    1    0  |   2.12  2.12  |    0.0   0.0  |   -17.2  -17.2  |   10.8  10.8
steady  50cm       4  |    1    0  |   2.26  2.26  |    0.0   0.0  |   -18.8  -18.8  |    8.4   8.4
steady  EasyStar   0  |    1    1  |   1.62  1.62  |    0.0   0.0  |    -9.7   -9.7  |   17.8  17.8
steady  EasyStar   1  |    1    1  |   1.70  1.70  |    0.0   0.0  |   -10.3  -10.3  |   15.9  15.9
steady  EasyStar   2  |    1    1  |   1.76  1.76  |    0.0   0.0  |   -10.9  -10.9  |   14.1  14.1
steady  EasyStar   3  |    1    1  |   1.83  1.83  |    0.0   0.0  |   -11.5  -11.5  |   12.2  12.2
steady  EasyStar   4  |    1    1  |   1.89  1.89  |    0.0   0.0  |   -12.0  -12.0  |   10.5  10.5
```

### 6.9 The descents without a pilot (findings C1, C4, leads L6)

Unpatched library, the scenario of `flight_test`: `./fallback_wind 20 > out/fallback_wind.csv`.

```
$ python3 -c 
import csv, collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('out/fallback_wind.csv')): g[(r['airframe'],float(r['wind']))].append(r)
print('airframe  wind  runs  landed  crashed  | start height | touch sink: median  max | fastest airspeed: median max | worst bank: median max')
for k,v in sorted(g.items()):
    n=len(v); s=sorted(float(r['touch_sink']) for r in v); f=sorted(float(r['fastest_airspeed']) for r in v); b=sorted(float(r['worst_bank']) for r in v)
    print(f'{k[0]:8s}  {k[1]:3.0f}   {n:3d}    {sum(r["end"]=="landed" for r in v):3d}     {sum(r["end"]=="crashed" for r in v):3d}    |  {sum(float(r["start_height"]) for r in v)/n:5.1f} m   |   {s[n//2]:5.2f}  {s[-1]:5.2f}    |   {f[n//2]:5.1f}  {f[-1]:5.1f}   |  {b[n//2]:5.1f}  {b[-1]:5.1f}')

airframe  wind  runs  landed  crashed  | start height | touch sink: median  max | fastest airspeed: median max | worst bank: median max
50cm        0    20     20       0    |   29.2 m   |    0.89   0.89    |     8.6    8.6   |   36.9   36.9
50cm        1    20     20       0    |   29.6 m   |    0.96   1.19    |     8.7    9.1   |   38.3   43.2
50cm        2    20     20       0    |   30.1 m   |    0.87   1.54    |     8.8    9.8   |   40.2   52.5
50cm        3    20     17       3    |   30.7 m   |    1.11   3.28    |     9.3   11.8   |   42.1   60.9
50cm        4    20     10      10    |   31.2 m   |    2.10   5.63    |    10.1   11.6   |   51.2   67.7
EasyStar    0    20     20       0    |   60.2 m   |    0.92   0.92    |    14.6   14.6   |   48.1   48.1
EasyStar    1    20     17       3    |   60.8 m   |    1.10   8.23    |    15.1   15.9   |   49.0   53.6
EasyStar    2    20     13       7    |   61.4 m   |    1.55   8.28    |    15.5   16.8   |   52.4   58.5
EasyStar    3    20     11       9    |   62.1 m   |    1.78   8.89    |    15.9   17.4   |   53.0   60.3
EasyStar    4    20      9      11    |   62.8 m   |    1.54   8.85    |    16.4   17.6   |   54.9   70.2
```

Patched build (records the touchdown): `./descent fallback model=0 seeds=20 > out/descent_fallback_m0.csv`, `model=3`, `./descent radio model=0 seeds=20`, `model=3`; `./descent fallback model=0 wind=0 seeds=1 height=15|60|100`; `python3 summarise_descent.py files`.

```
$ sh -c python3 summarise_descent.py out/descent_fallback_m0.csv out/descent_fallback_m3.csv out/descent_radio_m0.csv out/descent_radio_m3.csv out/descent_fallback_h15_calm.csv out/descent_fallback_h60_calm.csv out/descent_fallback_h100_calm.csv | cut -c1-300

out/descent_fallback_m0.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0    20 |   20      0       0   |   0.94   |     36.9  36.9    |        8.6       |      0  20   0   0      |       9.7   9.7   |     6.0   6.0   |  0.89 0.89 |    0   |     0 of  20   |   126.0  126.0  (mode ok 20)
50cm        2    20 |   20      0       0   |   0.95   |     40.2  52.5    |        9.8       |      0  20   0   0      |      10.7  12.3   |     6.1   7.9   |  0.87 1.54 |   12   |     0 of  20   |    31.1   96.2  (mode ok 20)
50cm        4    20 |   10     10       0   |   1.06   |     51.2  67.7    |       11.6       |      8   9   0   3      |      13.3  37.9   |     6.2  10.0   |  2.10 5.63 |   11   |     3 of  10   |    80.0  127.5  (mode ok 20)
50cm        6    20 |    4     16       0   |   1.19   |     58.6  76.3    |       12.7       |     11   3   0   6      |      15.2  48.4   |     5.3  13.5   |  3.32 6.65 |   11   |     2 of   4   |   179.6  297.6  (mode ok 20)
EasyStar    0    20 |   20      0       0   |   1.14   |     48.1  48.1    |       14.6       |      0   0   0  20      |      15.9  15.9   |     8.8   8.8   |  0.92 0.92 |    0   |    20 of  20   |   253.4  253.4  (mode ok 20)
EasyStar    2    20 |   13      7       0   |   1.35   |     52.4  58.5    |       16.8       |      4   0   0  16      |      15.4  29.7   |     9.8  16.8   |  1.55 8.28 |   14   |    13 of  13   |    85.6  129.5  (mode ok 20)
EasyStar    4    20 |    9     11       0   |   1.33   |     54.9  70.2    |       17.6       |      3   0   0  17      |      15.5  36.5   |     9.9  14.1   |  1.54 8.85 |   11   |     9 of   9   |   130.3  178.6  (mode ok 20)
EasyStar    6    20 |    4     16       0   |   1.53   |     57.2  80.0    |       19.2       |      7   0   0  13      |      21.3  38.2   |     9.3  18.9   |  4.36 11.42 |   10   |     3 of   4   |   270.2  353.0  (mode ok 20)

out/descent_fallback_m3.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0    20 |   20      0       0   |   0.94   |     36.9  36.9    |        8.6       |      0  20   0   0      |       9.7   9.7   |     6.0   6.0   |  0.89 0.89 |    0   |     0 of  20   |   126.0  126.0  (mode ok 20)
50cm        2    20 |   20      0       0   |   0.93   |     36.8  41.4    |        8.9       |      0  19   0   1      |      11.0  20.4   |     6.7   8.0   |  1.01 1.82 |   12   |     3 of  20   |    35.9  133.1  (mode ok 20)
50cm        4    20 |    7     13       0   |   0.96   |     38.4  47.8    |        9.6       |      4   5   0  11      |      25.5  47.7   |     5.8   9.8   |  2.29 4.01 |   11   |     4 of   7   |    83.8  153.5  (mode ok 20)
50cm        6    20 |    4     16       0   |   1.03   |     44.5  84.5    |       10.8       |      8   3   0   9      |      20.0  63.7   |     6.1  11.8   |  2.84 5.38 |   13   |     1 of   4   |   208.8  362.3  (mode ok 20)
EasyStar    0    20 |   20      0       0   |   1.14   |     48.1  48.1    |       14.6       |      0   0   0  20      |      15.9  15.9   |     8.8   8.8   |  0.92 0.92 |    0   |    20 of  20   |   253.4  253.4  (mode ok 20)
EasyStar    2    20 |   16      4       0   |   1.22   |     48.3  54.7    |       16.2       |      6   1   0  13      |      14.9  22.6   |     8.9  15.8   |  1.31 7.40 |    9   |    12 of  16   |    88.8  126.7  (mode ok 20)
EasyStar    4    20 |    3     17       0   |   1.25   |     50.5  55.4    |       15.9       |      2   0   0  18      |      20.7  42.7   |     9.9  14.2   |  2.74 5.62 |   10   |     2 of   3   |   117.0  234.2  (mode ok 20)
EasyStar    6    20 |    0     20       0   |   1.31   |     50.0  59.3    |       16.9       |      2   0   0  18      |      25.2  43.9   |    10.6  17.4   |  4.02 7.68 |   15   |     0 of   0   |   293.4  470.0  (mode ok 20)

out/descent_radio_m0.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0    20 |   20      0       0   |   1.00   |     19.0  19.4    |        6.8       |      0  20   0   0      |      18.2  18.3   |     6.5   6.6   |  1.02 1.05 |    0   |    20 of  20   |   236.4  240.4  (mode ok 20)
50cm        2    20 |   20      0       0   |   1.05   |     21.0  23.3    |        7.8       |      0  20   0   0      |      17.6  18.8   |     6.0   7.7   |  1.19 1.81 |    4   |    19 of  20   |    96.5  114.2  (mode ok 20)
50cm        4    20 |   19      1       0   |   1.09   |     23.8  26.9    |        9.3       |      3  12   0   5      |      17.3  21.1   |     8.1   9.8   |  1.47 2.04 |   13   |    14 of  19   |    45.8   82.3  (mode ok 20)
50cm        6    20 |   14      6       0   |   1.13   |     27.2  53.5    |       10.2       |      4  13   0   3      |      16.8  31.8   |     8.8  11.2   |  1.58 4.43 |   16   |     9 of  14   |   155.6  226.8  (mode ok 20)
EasyStar    0    20 |   20      0       0   |   0.95   |     21.5  22.4    |        9.0       |      0   0   0  20      |      19.2  19.4   |     8.6   8.8   |  0.94 0.98 |    0   |    20 of  20   |   202.0  215.7  (mode ok 20)
EasyStar    2    20 |   20      0       0   |   0.97   |     21.9  22.5    |       10.4       |      0   0   0  20      |      19.1  19.7   |     8.1  10.3   |  1.11 1.55 |    6   |    20 of  20   |    87.2  108.1  (mode ok 20)
EasyStar    4    20 |   20      0       0   |   0.97   |     22.3  23.0    |       11.7       |      0   0   0  20      |      19.4  21.4   |     8.5  12.4   |  1.15 1.77 |   10   |    20 of  20   |    37.8   67.0  (mode ok 20)
EasyStar    6    20 |   13      7       0   |   0.99   |     22.9  34.4    |       12.9       |      0   0   0  20      |      18.9  21.0   |    10.6  14.0   |  1.63 2.87 |   13   |    13 of  13   |   138.0  180.0  (mode ok 20)

out/descent_radio_m3.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0    20 |   20      0       0   |   1.00   |     19.0  19.4    |        6.8       |      0  20   0   0      |      18.2  18.3   |     6.5   6.6   |  1.02 1.05 |    0   |    20 of  20   |   236.4  240.4  (mode ok 20)
50cm        2    20 |   20      0       0   |   1.04   |     21.8  23.4    |        7.5       |      0  19   0   1      |      16.2  19.2   |     5.8   7.6   |  1.11 1.63 |    3   |    13 of  20   |    98.5  121.5  (mode ok 20)
50cm        4    20 |   18      2       0   |   1.07   |     24.6  30.1    |        8.4       |      3  15   0   2      |      15.3  22.9   |     6.9  10.4   |  1.41 2.01 |   12   |     9 of  18   |    46.7   84.0  (mode ok 20)
50cm        6    20 |   14      6       0   |   1.12   |     31.4  52.1    |        9.7       |      2  10   0   8      |      16.9  37.1   |     7.9  10.8   |  1.81 2.95 |   13   |     9 of  14   |   176.5  242.2  (mode ok 20)
EasyStar    0    20 |   20      0       0   |   0.95   |     21.5  22.4    |        9.0       |      0   0   0  20      |      19.2  19.4   |     8.6   8.8   |  0.94 0.98 |    0   |    20 of  20   |   202.0  215.7  (mode ok 20)
EasyStar    2    20 |   20      0       0   |   0.97   |     22.0  23.2    |       10.1       |      0   0   0  20      |      19.0  22.2   |     8.2   9.8   |  1.07 1.52 |    6   |    20 of  20   |    85.4  108.6  (mode ok 20)
EasyStar    4    20 |   19      1       0   |   0.98   |     24.4  27.4    |       11.0       |      0   0   0  20      |      19.2  27.1   |     8.4  11.9   |  0.96 1.69 |   11   |    19 of  19   |    49.9   99.2  (mode ok 20)
EasyStar    6    20 |   11      9       0   |   1.01   |     27.0  42.7    |       12.0       |      0   0   0  20      |      20.2  42.8   |     8.7  13.4   |  1.89 3.53 |    9   |    11 of  11   |   156.8  231.9  (mode ok 20)

out/descent_fallback_h15_calm.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0     1 |    1      0       0   |   0.98   |     37.2  37.2    |        8.6       |      0   1   0   0      |       9.9   9.9   |     6.0   6.0   |  0.85 0.85 |    0   |     0 of   1   |    61.8   61.8  (mode ok 1)
EasyStar    0     1 |    0      1       0   |   1.97   |     47.9  47.9    |       14.6       |      0   0   0   1      |      19.8  19.8   |    12.4  12.4   |  6.12 6.12 |    0   |     0 of   0   |    88.2   88.2  (mode ok 1)

out/descent_fallback_h60_calm.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0     1 |    1      0       0   |   0.92   |     37.2  37.2    |        8.6       |      0   1   0   0      |       9.7   9.7   |     6.0   6.0   |  0.89 0.89 |    0   |     0 of   1   |   309.0  309.0  (mode ok 1)
EasyStar    0     1 |    1      0       0   |   1.14   |     47.9  47.9    |       14.6       |      0   0   0   1      |      15.9  15.9   |     8.8   8.8   |  0.92 0.92 |    0   |     1 of   1   |   252.3  252.3  (mode ok 1)

out/descent_fallback_h100_calm.csv
airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance media
50cm        0     1 |    1      0       0   |   0.91   |     37.2  37.2    |        8.6       |      0   1   0   0      |       9.7   9.7   |     6.0   6.0   |  0.89 0.89 |    0   |     0 of   1   |   503.8  503.8  (mode ok 1)
EasyStar    0     1 |    1      0       0   |   1.07   |     48.1  48.1    |       14.7       |      0   0   0   1      |      15.7  15.7   |     8.8   8.8   |  0.97 0.97 |    0   |     1 of   1   |   398.1  398.1  (mode ok 1)
```

### 6.10 Wind from another side; the glider carried tail to wind (finding C5)

`./holds_stats model=0 from=90 wind=4 seeds=10 > out/holds_m0_from90_w4.csv`, likewise 180 and 270;
`./tailwind FROM W 20 > out/tailwind_FROM_wW.csv`; `./tailwind 0 W 20 5 NOSE > out/turn_wW_tail5_noseNOSE.csv`
(5 s tail to wind, NOSE s nose to wind, then thrown into the wind).

```
$ sh -c python3 compare_holds.py north=out/holds_m0.csv east=out/holds_m0_from90_w4.csv south=out/holds_m0_from180_w4.csv west=out/holds_m0_from270_w4.csv | grep -A6 'wind 4 m/s' | cut -c1-250
50cm, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  north      level  0  circle  0  |     0.61       -2.16    2.13  |   0.52     0.79   1.43  |  2.04      9.6   |   2.38     1.39    0.88   3.18   |     2.68     |    2.09      0.42   0.127  |         -8.9/  8.0       -2.38/ 2.25     1.22
  east       level  0  circle  0  |     0.59       -1.78    1.87  |   0.55     0.82   1.44  |  2.07      9.5   |   2.28     1.37    0.68   3.14   |     2.72     |    2.14      0.44   0.130  |         -7.7/  8.0       -2.51/ 2.26     1.04
  south      level  1  circle  1  |     0.82       -9.33    2.12  |   0.78     0.23   2.06  |  4.78    136.9   |   2.16     6.67    0.68   3.21   |     3.25     |    2.67      0.94   0.153  |       -173.5/105.4       -14.81/ 2.69     1.12
  west       level  0  circle  0  |     0.60       -1.83    1.99  |   0.54     0.78   1.43  |  2.06      9.6   |   2.14     1.38    0.68   3.14   |     2.71     |    2.11      0.43   0.130  |         -7.7/  8.2       -2.32/ 2.15     1.04

--
EasyStar, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  north      level  0  circle  0  |     0.61       -2.24    2.56  |   0.54     0.81   1.35  |  0.68      3.1   |   1.55     1.48    0.69   3.17   |     2.19     |    0.44      0.44   0.073  |         -3.2/  2.8       -2.18/ 2.58     1.40
  east       level  0  circle  0  |     0.62       -1.49    2.61  |   0.57     0.84   1.34  |  0.68      3.1   |   1.62     1.37    0.69   2.94   |     2.17     |    0.45      0.44   0.075  |         -2.3/  2.8       -2.12/ 2.63     0.99
  south      level  2  circle  2  |     0.70       -4.83    3.71  |   0.75     0.56   1.93  |  1.54     55.1   |   1.90     8.19    0.71   2.94   |     2.14     |    0.53      0.71   0.081  |         -3.2/ 82.2       -12.43/ 5.03     0.96
  west       level  0  circle  0  |     0.62       -1.66    2.56  |   0.57     0.83   1.34  |  0.69      3.0   |   1.63     1.35    0.69   2.94   |     2.15     |    0.44      0.43   0.075  |         -2.9/  2.9       -2.00/ 2.50     0.97

```

```
$ cat out/tailwind_summary.txt
wind from  W10  airframe | runs | tube written off within 3 s of the throw | by 30 m | runs with true airspeed below 0.7 of cruise | lowest true airspeed share | largest bank | mean wind estimate in the hand vs truth (north component)
      0     4   50cm     |  20  |    0   |   0  |   0  |   0.79  |     9.6  |  -3.02 vs -3.02
      0     4   EasyStar |  20  |    0   |   0  |   0  |   0.81  |     3.1  |  -3.02 vs -3.02
     90     4   50cm     |  20  |    0   |   0  |   0  |   0.78  |     9.5  |  -0.97 vs -0.20
     90     4   EasyStar |  20  |    0   |   0  |   0  |   0.83  |     3.1  |  -0.97 vs -0.20
     90     6   50cm     |  20  |    0   |   0  |   0  |   0.71  |    30.8  |  -1.35 vs -0.29
     90     6   EasyStar |  20  |    0   |   0  |   0  |   0.76  |    14.7  |  -1.35 vs -0.29
    135     4   50cm     |  20  |    0   |   0  |   0  |   0.78  |     9.2  |  -0.45 vs  1.80
    135     4   EasyStar |  20  |    0   |   0  |   0  |   0.82  |     3.3  |  -0.45 vs  1.80
    180     2   50cm     |  20  |    0   |   0  |   0  |   0.88  |     5.0  |  -0.45 vs  1.31
    180     2   EasyStar |  20  |    0   |   0  |   0  |   0.89  |     2.3  |  -0.45 vs  1.31
    180     3   50cm     |  20  |    1   |   1  |   1  |   0.30  |   149.8  |  -0.45 vs  1.97
    180     3   EasyStar |  20  |    1   |   1  |   1  |   0.49  |    52.7  |  -0.45 vs  1.97
    180     4   50cm     |  20  |    1   |   1  |   1  |   0.23  |   136.9  |  -0.45 vs  2.62
    180     4   EasyStar |  20  |    2   |   2  |   1  |   0.56  |    55.1  |  -0.45 vs  2.62
    180     6   50cm     |  20  |   14   |  14  |  15  |   0.09  |   153.3  |  -0.45 vs  3.94
    180     6   EasyStar |  20  |   14   |  14  |   7  |   0.33  |    92.2  |  -0.45 vs  3.94

[exited with code 0]
```

```
$ python3 show.py out/tailwind_180_w4.csv from,wind
airframe  seed  wind_est_in_hand  wind_true_in_hand  wind_est_1s  tube_failed_3s  tube_failed_at_30m  engaged  airspeed_est_end  airspeed_true_end  lowest_true_airspeed_share  largest_bank  lowest_height_error     end
    50cm     1             -1.11               4.94        -0.87               1                   1        1              6.21               8.81                       0.227         136.9                -9.33  flying
    50cm     2             -0.53               3.15         2.24               0                   0        1              7.30               7.00                       0.897           9.1                -1.07  flying
    50cm     3             -0.65               2.12         1.50               0                   0        1              6.40               6.15                       0.913           7.6                -0.95  flying
    50cm     4             -0.40               1.91         1.21               0                   0        1              6.99               6.68                       0.892           7.0                -1.34  flying
    50cm     5             -0.52               3.08         1.62               0                   0        1              7.62               8.06                       0.904           7.3                -0.92  flying
    50cm     6             -0.36               2.44         1.78               0                   0        1              7.53               7.36                       0.824           7.4                -1.04  flying
    50cm     7             -0.67               2.12         1.59               0                   0        1              6.46               6.25                       0.788           6.3                -1.65  flying
    50cm     8             -0.55               2.13         1.95               0                   0        1              6.85               6.81                       0.831           8.0                -1.69  flying
    50cm     9             -0.61               1.19         1.02               0                   0        1              7.50               7.34                       0.837           7.4                -1.17  flying
    50cm    10             -0.33               3.37         1.39               0                   0        1              7.10               7.30                       0.806           7.7                -1.01  flying
    50cm    11             -0.50               2.23         1.17               0                   0        1              6.96               6.49                       0.808           5.0                -2.01  flying
    50cm    12             -0.23               1.49         1.42               0                   0        1              7.47               7.65                       0.850           8.1                -1.34  flying
    50cm    13             -0.08               4.27         1.50               0                   0        1              7.02               7.05                       0.899           7.1                -1.64  flying
    50cm    14             -0.71               2.60         1.45               0                   0        1              7.04               6.87                       0.896           6.6                -0.95  flying
    50cm    15             -0.46               1.49         1.66               0                   0        1              7.56               7.11                       0.775           7.0                -1.77  flying
    50cm    16             -0.04               2.25         2.34               0                   0        1              6.67               7.01                       0.851           6.6                -1.74  flying
    50cm    17             -0.15               3.50         2.16               0                   0        1              7.47               7.34                       0.900           6.7                -1.87  flying
    50cm    18             -0.36               2.78         1.90               0                   0        1              7.01               6.86                       0.807           7.4                -0.41  flying
    50cm    19             -0.71               2.56         0.87               0                   0        1              7.39               7.47                       0.831           6.6                -0.91  flying
    50cm    20             -0.09               2.87         2.43               0                   0        1              6.87               7.58                       0.863           7.4                -1.58  flying
EasyStar     1             -1.11               4.94        -0.92               1                   1        1              8.50              13.55                       0.556          55.1                -4.83  flying
EasyStar     2             -0.53               3.15        -0.23               1                   1        1              8.52              10.24                       1.009           1.8                -0.67  flying
EasyStar     3             -0.65               2.12         1.51               0                   0        1              9.29               9.30                       0.895           2.4                -0.67  flying
EasyStar     4             -0.40               1.91         1.19               0                   0        1              9.26               9.58                       0.908           3.3                -1.20  flying
EasyStar     5             -0.52               3.08         1.60               0                   0        1              8.89               8.84                       0.912           2.7                -1.27  flying
EasyStar     6             -0.36               2.44         1.75               0                   0        1              8.77               8.78                       0.928           2.3                -0.94  flying
EasyStar     7             -0.67               2.12         1.57               0                   0        1              8.91               8.72                       0.863           2.6                -1.21  flying
EasyStar     8             -0.55               2.13         1.91               0                   0        1              9.05               9.59                       0.882           3.0                -1.17  flying
EasyStar     9             -0.61               1.19         0.98               0                   0        1              9.06               8.65                       0.897           2.0                -1.19  flying
EasyStar    10             -0.33               3.37         1.36               0                   0        1              8.78               8.74                       0.828           2.4                -1.19  flying
EasyStar    11             -0.50               2.23         1.13               0                   0        1              9.40               8.95                       0.821           2.1                -2.21  flying
EasyStar    12             -0.23               1.49         1.40               0                   0        1              9.29               9.06                       0.907           2.2                -1.49  flying
EasyStar    13             -0.08               4.27         1.54               0                   0        1              8.78               8.47                       0.871           3.2                -1.56  flying
EasyStar    14             -0.71               2.60         1.44               0                   0        1              8.86               8.35                       0.908           2.0                -0.88  flying
EasyStar    15             -0.46               1.49         1.63               0                   0        1              8.30               7.70                       0.868           2.3                -1.58  flying
EasyStar    16             -0.04               2.25         2.32               0                   0        1              9.82              10.00                       0.816           3.3                -1.64  flying
EasyStar    17             -0.15               3.50         2.12               0                   0        1              9.99              10.56                       0.904           2.9                -1.02  flying
EasyStar    18             -0.36               2.78         1.85               0                   0        1              9.57               9.44                       0.839           2.2                -0.68  flying
EasyStar    19             -0.71               2.56         0.85               0                   0        1              8.67               8.57                       0.889           1.9                -0.73  flying
EasyStar    20             -0.09               2.87         2.40               0                   0        1              9.32               9.52                       0.894           2.0                -1.72  flying
```

```
$ python3 -c 
import csv
print('thrown INTO the wind after 5 s held tail to wind:  W10  nose-to-wind time  airframe | runs | tube written off in the hand | within 3 s of the throw | by 30 m | runs below 0.7 of cruise | lowest true airspeed share | largest bank')
for w,n in (('4','0.1'),('6','0.1'),('6','3')):
    rows=list(csv.DictReader(open(f'out/turn_w{w}_tail5_nose{n}.csv')))
    for af in ('50cm','EasyStar'):
        v=[r for r in rows if r['airframe']==af]
        print(f"   W10 {w}  nose {n:>3s} s  {af:8s} | {len(v)} | {sum(int(r['tube_failed_in_hand']) for r in v):2d} | {sum(int(r['tube_failed_3s']) for r in v):2d} | {sum(int(r['tube_failed_at_30m']) for r in v):2d} | {sum(float(r['lowest_true_airspeed_share'])<0.7 for r in v):2d} | {min(float(r['lowest_true_airspeed_share']) for r in v):.2f} | {max(float(r['largest_bank']) for r in v):.1f}")

thrown INTO the wind after 5 s held tail to wind:  W10  nose-to-wind time  airframe | runs | tube written off in the hand | within 3 s of the throw | by 30 m | runs below 0.7 of cruise | lowest true airspeed share | largest bank
   W10 4  nose 0.1 s  50cm     | 20 |  0 |  2 |  2 |  0 | 0.80 | 23.5
   W10 4  nose 0.1 s  EasyStar | 20 |  0 |  2 |  2 |  0 | 0.83 | 3.2
   W10 6  nose 0.1 s  50cm     | 20 |  0 | 10 | 10 |  9 | 0.14 | 154.4
   W10 6  nose 0.1 s  EasyStar | 20 |  0 | 13 | 13 |  0 | 0.78 | 4.1
   W10 6  nose   3 s  50cm     | 20 | 12 | 12 | 12 |  7 | 0.00 | 147.3
   W10 6  nose   3 s  EasyStar | 20 | 12 | 12 | 12 |  1 | 0.58 | 95.0
```

### 6.11 Smaller checks (part 4)

Mean wind halved, or turned by 90 degrees, within 5 s from 60 s after the throw, W10 = 4 m/s, 10 seeds:
`./holds_stats model=0 wind=4 seeds=10 lull=0.5 lulltime=60 lullseconds=5`, `... shift=90 shifttime=60 shiftseconds=5`.

```
$ sh -c python3 compare_holds.py repo=out/holds_m0.csv repo+lull=out/holds_m0_lull_w4.csv repo+shift=out/holds_m0_shift_w4.csv MIL=out/holds_m3.csv MIL+lull=out/holds_m3_lull_w4.csv | grep -A7 'wind 4 m/s' | cut -c1-250
50cm, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  repo       level  0  circle  0  |     0.61       -2.16    2.13  |   0.52     0.79   1.43  |  2.04      9.6   |   2.38     1.39    0.88   3.18   |     2.68     |    2.09      0.42   0.127  |         -8.9/  8.0       -2.38/ 2.25     1.22
  repo+lull  level  0  circle  0  |     0.62       -2.02    1.97  |   0.56     0.77   1.38  |  2.11      9.7   |   2.29     1.38    0.68   3.14   |     2.80     |    2.27      0.49   0.132  |         -8.7/  9.7       -2.37/ 2.13     0.99
  repo+shift level  0  circle  0  |     0.64       -2.79    1.88  |   0.53     0.82   1.41  |  2.12     11.0   |   2.24     1.38    0.68   3.14   |     2.76     |    2.17      0.43   0.136  |         -7.4/  7.9       -2.31/ 2.27     0.85
  MIL        level  0  circle  0  |     0.64       -2.17    2.04  |   0.33     0.89   1.28  |  2.13      9.4   |   1.33     0.49    0.92   3.21   |     1.13     |    1.18      0.33   0.126  |         -8.8/  8.1       -2.51/ 2.23     0.74
  MIL+lull   level  0  circle  0  |     0.54       -1.68    1.92  |   0.31     0.92   1.26  |  1.66      8.6   |   1.05     0.57    0.69   3.14   |     0.89     |    0.93      0.33   0.105  |         -4.3/  4.2       -1.61/ 1.47     0.39

--
EasyStar, wind 4 m/s, 20 seeds   (test limits: height -4.5/+4.5 m, speed 0.61..1.47 of cruise, bank +-13 deg, attitude error 6.0 deg, speed error 2.30 m/s; circle: bank +-15, height +-5.0, attitude 6.8)
  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.
  repo       level  0  circle  0  |     0.61       -2.24    2.56  |   0.54     0.81   1.35  |  0.68      3.1   |   1.55     1.48    0.69   3.17   |     2.19     |    0.44      0.44   0.073  |         -3.2/  2.8       -2.18/ 2.58     1.40
  repo+lull  level  0  circle  0  |     0.64       -1.72    2.56  |   0.57     0.80   1.33  |  0.70      3.1   |   1.47     1.36    0.69   2.91   |     2.21     |    0.46      0.47   0.076  |         -2.5/  3.0       -2.22/ 2.21     0.94
  repo+shift level  0  circle  0  |     0.65       -2.75    2.41  |   0.56     0.84   1.33  |  0.70      3.1   |   1.40     1.37    0.69   2.88   |     2.22     |    0.47      0.45   0.079  |         -2.9/  2.7       -2.15/ 2.38     0.96
  MIL        level  3  circle  0  |     0.61       -1.94    2.40  |   0.32     0.93   1.24  |  1.40     16.7   |   1.23     0.58    0.69   3.18   |     0.88     |    0.32      0.34   0.061  |         -5.3/  5.9       -2.50/ 2.28     0.81
  MIL+lull   level  0  circle  0  |     0.55       -1.46    1.87  |   0.32     0.95   1.19  |  1.18      5.4   |   1.00     0.59    0.69   2.89   |     0.71     |    0.28      0.32   0.054  |         -2.6/  2.9       -1.64/ 1.55     0.44

```

Ground effect, flight model alone: `gcc -std=c17 -O2 -I/work/AI-glider/sim/include -Ipatched ground_effect.c patched/aircraft_patched.c -lm -o ground_effect && ./ground_effect`

```
$ cat out/ground_effect.csv
airframe,case,ground_effect,touch_sink,touch_airspeed,touch_pitch_deg,distance_from_2m,time_from_2m
50cm,hands off,0,0.855,5.905,-5.07,13.39,2.29
50cm,hands off,1,0.863,5.921,-5.72,13.36,2.29
50cm,flare,0,2.419,6.105,-13.19,10.73,1.86
50cm,flare,1,2.410,6.108,-13.29,10.74,1.86
EasyStar,hands off,0,0.829,8.161,-4.02,19.20,2.37
EasyStar,hands off,1,0.845,8.201,-4.76,19.08,2.35
EasyStar,flare,0,2.641,7.007,-10.60,25.94,3.48
EasyStar,flare,1,2.620,7.019,-10.65,25.98,3.49
```
