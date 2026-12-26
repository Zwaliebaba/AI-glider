# Specialist E: simulation engine and cockpit

Repository `/work/AI-glider` at `b1a6712`, read only. Every number below comes from a probe in
`/work/realism-review/E/` unless it is marked as derivation, reading or judgement.
What could not be run: `main.cpp`, `transmitter.cpp`, `renderer.cpp` (Windows and Direct3D 12). `scene.cpp`
has no Windows code, so the camera was run on Linux. Statements about the real-time loop, the stick input,
the picture chain and the on-screen instruments are from reading the code.

## 1. Verdict

- **Software verification:** the engine is not the weak point. RK4 at 1 ms is 24 to 85 times inside its stability limit and its error is 1e-10 m after 20 s; gusts and sensor noise have the statistics the code states at any step up to 20 ms. Three things limit trust: the loop has none of the delays of the real boards, and on top of the known board timing only 20 to 30 ms remain before the 50 cm glider's test bands fail (E2); one seed is not one flight across compilers (E3); verdicts taken on an exactly symmetric start or on one seed (E1, E4).
- **Pilot practice:** the hand launch learned here is a knife edge that exists only in the simulator's exact symmetry: with 0.01° of bank at release, or in two of three throws into 2 m/s of gusty wind, the hands-off throw of the 50 cm glider ends in what the simulator itself calls a crash (E1). The pilot's view draws the glider up to 5 times too large and shows airspeed with a stall warning (E5); the roll stick reaches the rudder only inside the PC program (E6).
- **Design numbers:** the integrator adds nothing to the uncertainty of speeds, sink and power (error below 1e-9 m after 20 s of smooth flight). D8 as worded ("a hands-off throw lands softly") is true for one initial condition of measure zero.

## 2. Findings

```
ID:         E1
Title:      The hands-off throw and every stall sit on an unstable symmetric state: 0.01 deg of bank, or gusts in
            two throws of three, turn the 50 cm glider's "soft landing" into a crash; round-off picks the wing that drops
Class:      numerical
Where:      sim/src/aircraft.c coefficients() as integrated by aircraft_step(); simulator/tests/flight_test.cpp
            hands_off_throw_lands(); simulator/src/flight.cpp Flight::launch()
Now:        CL = clamp(a*alpha, +-CLmax) up to alpha_s = CLmax/a (8.47 deg, 50 cm), then a linear blend over 3 deg to
            1.1 sin(2 alpha) clamped to +-0.8: the panel slope jumps from +4.36/rad to about (0.43-0.95)/0.0524 = -9.9/rad.
            Roll damping changes sign; the lateral states are exactly zero in a symmetric start and stay exactly zero.
            The throw is always 7.5 m/s, 3 deg nose up, bank 0, roll rate 0, and the test runs it in calm air only.
Reality:    No hand throw has zero bank and zero roll rate and no air is still: a real launch is a distribution
            (degrees of bank, tenths of m/s; judgement, no measurement exists). A verdict must hold on a neighbourhood
            of the nominal state, not on the state. What the real post-stall slope is belongs to the aerodynamics
            briefs; here only: the simulated outcome is decided by perturbations of 1e-9 rad/s.
Effect:     (a) 50 cm, calm air, throw of flight_test through the unmodified simulator: bank at release 0 -> landed,
            sink 1.62 m/s, 18.15 m. Bank 0.01 deg -> CRASHED by the simulator's own rule (sink 2.45 m/s against
            < 2.0), 15.65 m, bank reaches 22.8 deg; 5 deg -> 2.55 m/s. Thrown level into the simulator's own wind:
            2 m/s: 27 of 40 seeds crash (mean sink 2.76, worst 4.80 m/s); 4 m/s: 32 of 40.
            EasyStar: calm air landed up to 5 deg of bank (sink 1.62 to 1.65); wind 2: 3 of 40 crash; wind 4: 20 of 40.
            The EasyStar model alone, thrown slow at 6.0 m/s: bank 0 stays 0; bank 0.1 deg reaches 26 deg.
            (b) Growth rate behind it: two flights that differ by 1e-9 rad/s of roll rate, +12 deg elevator: bank
            difference 4.3e-9 deg at 0.2 s, 4.75 deg at 0.5 s (50 cm: 69/s, doubling every 10 ms); EasyStar 45/s,
            15 ms. Frozen-point eigenvalues through the stall: largest real part +27/s (50 cm), +67/s (EasyStar).
            (c) Held stall from an exactly level start, 4 s: 50 cm bank at 4 s is -73.9 deg at dt 2 ms, +73.9 at 1 ms,
            +73.9 at 0.5 ms, -73.7 at 0.25 ms, and the sign flips again with -ffp-contract=fast; height lost 30.7 to
            31.1 m. EasyStar: +39 to +73 to -71 deg, 8.5 to 11.5 m. With 1e-6 deg of bank at the start all five step
            sizes and all five builds agree to two decimals (50 cm +74.49 deg, 32.46 m; EasyStar +69.85 deg, 11.66 m):
            the integrator converges through the stall, the starting state does not determine the flight.
            (d) In the nominal 50 cm throw a wing panel is inside the 3 deg blend for 0.375 s (largest alpha 8.78 deg
            against onset 8.47): the throw brushes the kink. Thrown at 6.75 or 6.0 m/s no wing drops (the bank
            never exceeds its value at release).
Evidence:   probe: ./throw_flight (throw_flight.out), ./throw_tilt, sh run_stall_repro.sh (stall_repro.out),
            ./lin | python3 eig.py (lin.out: twins, kink counts, frozen-point eigenvalues), ./conv (conv.out)
Touches:    software verification and design numbers: D8 (the test verdict flips), D11, D4 ("or the tip stalls");
            pilot practice: D13 (the launch practised here stalls and drops a wing in 2 of 3 throws in 2 m/s wind)
Change:     1. Tests (this brief): never start on the symmetric state. Throw with bank +-2 deg, speed +-0.5 m/s, in
               0, 2 and 4 m/s of wind over 40 seeds; assert the share that lands softly. The scatter is guessed until
               stage-3 logs of real throws give it. Same for any test that reaches the stall.
            2. Model (for the aerodynamics briefs to size): make CL(alpha) C1 across alpha_s, for example
               CL = (1-s) a alpha + s CL_plate(alpha), s = smoothstep((|alpha| - alpha_s + w/2)/w), and take w and
               the post-stall curve from published section data at Re 30k to 60k. Both parameters are guessed today.
            3. The integrator and the 1 ms step need no change.
Test:       hands_off_throw_lands over the scatter set with a stated pass share; plus a mirror test: bank +e and -e
            at release must give mirrored flights to 1e-6 m (catches asymmetry bugs that the symmetric start hides).
Effort:     S for the tests; M for the blend once data exists
Confidence: high for the numbers: unmodified libraries, independent of step size and compiler once the start is not
            exactly symmetric. Low on what the real glider does beyond the stall: no data was opened.
```

```
ID:         E2
Title:      The control loop has none of the delays of the real boards; the 50 cm glider's lateral loop is lost
            at 60 ms of extra delay and the known board timing alone costs 17 to 19 % of bank holding
Class:      missing effect
Where:      simulator/src/flight.cpp Flight::advance(), step_autopilot_link(), step_supervisor(), step_servos()
Now:        Every millisecond: wind, autopilot frame, supervisor, servo, airframe, ground, sensors and control.
            A frame goes out every 10 ms before that millisecond's control step, so it carries the result of 5 ms
            earlier (6000 of 6000 frames in 60 s: 1456 equal only the earlier result, 0 only the current one). The
            supervisor acts in the same millisecond. Servo: d[k+1] = d[k] + (u[k] - d[k]) dt/tau, tau = 40 ms, with no
            dead time and no pulse frame. Inertial sample = mean of the last five 1 ms values.
            Pure delay from sensor to servo command: about 2.5 ms (averaging) + 5 ms.
Reality:    u_servo(t) = u(t - T_wire - T_phase - T_latch - T_pulse - T_dead). From supervisor/target (read):
            T_latch uniform 0..20 ms (hardware.c: SERVO_PERIOD_US = 20000, compare register "changed only between
            pulses"); T_pulse 1..2 ms; T_phase uniform 0..5 ms (main.c: UPDATE_MS = 5); T_wire = 26 bytes * 10 bits /
            420000 baud = 0.62 ms (crsf.h). Known part: 15 ms mean, 28 ms worst. Not known: servo dead time, the
            filter delay of the inertial chip, the step time of the flight computer ("has not been measured",
            flight/README.md; no flight-computer target exists in the tree).
Effect:     50 cm, level flight on the autopilot, seeds 1..5, 60 s each, bank RMS:
            wind 4 m/s: 2.09 deg now; 2.45 (+17 %) with the known board timing; 2.72 (+30 %) with 10 ms of servo dead
            time added; 3.05 (+46 %) with 20 ms. Wind 2 m/s: 1.08; 1.29 (+19 %); 1.47 (+36 %); 1.71 (+58 %).
            Pure extra delay on the frames, wind 4: +10 ms 2.29 (+10 %), +40 ms 3.19 (+53 %), +50 ms 3.77 (+80 %) and
            the bands of autopilot_test `holds` fail (4 checks, 3 of 30 flights); +60 ms: 4 of 5 flights lost (bank
            78 deg). Wind 2: lost at +100 ms. Unstable window 60 to 160 ms, stable again at 200 to 300 ms (2.69,
            2.18 deg); interpretation: the delayed roll-rate feedback meets the Dutch roll (10.25 rad/s, damping
            0.26; the roll rate oscillates at 2.2 Hz when control is lost).
            EasyStar: 0.76 deg at 0 ms, 0.78 at 60 ms, 1.53 at 300 ms, none lost.
            With the known board timing `holds` (30 flights) still passes: 0 of 600 checks. With 20 ms more it
            passes, with 30 ms more one check fails, with 40 ms more nine fail in 4 flights (all 50 cm): 20 to
            30 ms of margin remain for the three unmeasured delays together.
Evidence:   probe: ./sched (sched.out); ./delay 4, ./delay 2 (delay_wind4.out, delay_wind2.out); ./delay 4 board,
            ./delay 2 board (delay_board.out); X_LINK=<ms> ./seeds_x holds 1 5 (x_link.out); X_PWM=20 X_DELAY=2
            X_LINK=3 ./seeds_x holds 1 5 (x_real.tsv) and with X_LINK=23, 33, 43, 53 (x_board.out). The instrumented
            copy with its knobs at default reproduces the library build byte for byte (cmp x_baseline.tsv
            seeds_holds_1_5.tsv).
Touches:    software verification: D4 (rudder per roll rate was tuned on a loop without these delays), D6, D7
Change:     In step_supervisor()/step_servos(): (a) take over `wanted_` only when now_ms_ % T_pwm == 0, T_pwm = 20 ms;
            (b) pass it through a first-in-first-out delay of T_pulse + T_dead before the 40 ms lag; (c) deliver
            autopilot frames T_wire + T_phase later. Parameters: T_pwm, T_phase, T_wire from supervisor/target
            (known); T_dead and tau from a bench step response of the servo actually bought (guessed 10 ms until
            then); inertial filter delay from the data sheet of the chosen chip; flight-computer step time from a
            stage-2 measurement. Until measured, run the tests at the guess and at twice the guess.
Test:       autopilot_test `holds` and `rescues` pass with nominal delays and with T_dead + 20 ms; a margin test
            asserts that 20 ms on top of nominal still passes, so a later gain change cannot spend the margin unseen.
Effort:     S
Confidence: high for the simulated numbers; medium for the real budget, because servo, chip and processor are unmeasured
```

```
ID:         E3
Title:      One seed is not one flight: g++ and clang++ already fly 84 m apart after a minute
Class:      defect
Where:      simulator/src/sensors.h Sensors::noise3(); sensors.cpp (two GNSS vec3(noise(..), noise(..), noise(..)));
            simulator/src/flight.cpp Flight::step_wind(); std::normal_distribution throughout
Now:        vec3(noise(s), noise(s), noise(s)): C++ leaves the order of the three draws to the compiler.
            std::normal_distribution<double>: the algorithm is left to the library (std::mt19937 itself is fixed).
            The interactive program seeds with GetTickCount() and does not show the seed (read).
Reality:    Requirement, not physics: the flight must be a function of the seed alone, because CI runs Ubuntu and
            Windows and the test bands were measured on one of them.
Effect:     Seed 2, first gyro sample: g++ (-0.009585, +0.007735, -0.004117), clang++ with the same library
            (-0.004117, +0.007735, -0.009585): first and third draw swapped. Whole flight, 50 cm, seed 1, wind 4 m/s,
            autopilot: position differs 4.3 m after 10 s on the autopilot and 83.5 m after 60 s; EasyStar 57.7 m.
            clang++ with libc++: the gusts differ from the first step (0.9 to 2.7 m/s), 100.6 m and 164 m.
            For comparison: -O0 against -O3 identical in every digit; -mfma -ffp-contract=fast 8.5 cm after 60 s;
            sin, cos, asin, acos, atan2, log and exp each perturbed by 1 ulp: 0.4 to 1.3 cm. Contraction and maths
            libraries are immaterial.
            Verdicts: 0 of 12 600 checks failed in 630 `holds` flights and 0 of 2400 in 800 `rescues`, so the
            population is safe; tests close to a band flip with the draw (E4). The repository records it:
            commit 10f782d, "Compilers draw different random numbers, so only Windows saw it."
Evidence:   probe: ./sens_gcc first, ./sens_clang first, ./sens_libcxx first (sens_first.out); sh run_repro.sh <repo>
            (repro.out); sh run_repro.sh <repo> fixed/ (repro_fixed.out); source: git show 10f782d
Touches:    software verification: every verdict of autopilot_test (D2, D6, D7, D9); pilot practice: a session that
            went wrong cannot be replayed
Change:     Replace the distribution by a fixed algorithm on raw generator words and sequence the draws:
              u, v = (random() + 0.5) * 2 / 2^32 - 1;  s = u*u + v*v;  accept if s < 1;  n = u * sqrt(-2 ln(s) / s)
            and write the three components as three statements. Verified in fixed/ (make_fixed.py): gcc -O0, gcc -O3,
            clang and clang with libc++ agree in every printed digit over 60 s; contraction and a 1-ulp logarithm
            leave at most 3.7 cm. Show the seed on screen and accept it on the command line. No physical parameter.
Test:       golden values on both CI platforms: the first six draws for seed 1 exactly, and the position after 60 s
            of the `holds` flight to 0.5 m
Effort:     S (about 25 lines)
Confidence: high for g++, clang++ and libc++ (run). MSVC was not run here: inferred from the standard and from the
            repository's own commit message. The bands must be measured again after the change, since every seed
            then gives a new flight.
```

```
ID:         E4
Title:      Fault verdicts rest on one seed each: the blocked airspeed tube on the 50 cm glider leaves its band
            in 2 of 100 seeds
Class:      validation gap
Where:      simulator/tests/autopilot_test.cpp broken_sensor() (seed 11), radio_loss() (5), motor_failure() (9),
            two_broken_sensors() (17), rescues() (13)
Now:        One flight per case with a fixed seed; pass if every value is inside its band.
Reality:    The verdict that matters is a share of flights: P(inside the band) >= p over the gusts and sensor errors
            the model can draw.
Effect:     broken_sensor(50 cm, airspeed), "highest speed, share of cruise", seeds 1..100: mean 1.213, sd 0.059,
            largest 1.393 against the limit 1.35; seeds 25 (1.356) and 46 (1.393) fail; the test's seed 11 gives 1.287.
            All other fault cases: 0 failures (800 flights, 4800 checks, 2 failed). Radio loss, motor failure, two
            failures: 0 of 1800 checks in 600 flights. `rescues`, 800 flights: height lost 1.76 to 3.64 m against the
            15 m of D7, a factor 4 in hand. `holds`, 630 flights: 0 failures; tightest value 50 cm at 4 m/s, highest
            speed 1.454 against 1.47.
Evidence:   probe: sh make_seeds.sh; sh run_seeds.sh; python3 summarise.py (seeds_summary_other.out,
            seeds_summary_holds_rescues.out). `./seeds holds 1 5` and the prebuilt autopilot_test both give 0 failures.
Touches:    software verification: D9 (2 % of flights exceed a speed band by up to 3 % of cruise: a band question,
            not a safety one); D2 and D7 confirmed over 100 and 200 seeds
Change:     Loop each fault case over 20 seeds (about 0.3 s per flight, one minute more test time) and state the band
            as "all of 20". Widen the upper speed band of the blocked-tube case from 1.35 to 1.40 or accept 2 %.
            No physical parameter.
Test:       the loop itself; after E3 measure the bands again
Effort:     S
Confidence: high: the test's own code with only the seed replaced
```

```
ID:         E5
Title:      The pilot's view draws the glider at constant size from 7 to 80 m, up to 5 times larger than the eye
            would see it, without horizon, beside an airspeed read-out with stall warning
Class:      wrong magnitude
Where:      simulator/src/scene.cpp CameraRig::update() (pilot view); simulator/src/main.cpp, the rows[] of the panel
Now:        half_height = clamp(4 m / d, 0.05, 0.55); field of view = 2 atan(half_height): 57.6 deg within 7.3 m,
            5.72 deg beyond 80 m. Span on screen = b / (2 * 4 m) of the picture height, independent of d:
            67.5 of 1080 lines for 0.50 m, 184 for 1.37 m. The panel shows airspeed to 0.1 m/s, red below 5.3 and
            6.8 m/s, height, climb and distance, and no key hides it (read).
Reality:    theta = 2 atan(b / 2d): 0.50 m at 84.5 m is 0.34 deg; at 153 m 0.19 deg. The pilot in the field has the
            horizon in view and no instruments. (Visual acuity about 1 arcmin: from memory, unverified.)
Effect:     Assumed desk: picture 0.299 m high (24 inch) seen from 0.60 m = 28.0 deg, 1.55 arcmin per line. Size at
            the eye in the simulator divided by the real size: 1.19 at 19 m, 2.3 at 37 m, 4.06 at 65 m, 4.98 beyond
            80 m: at 153 m the glider looks as the real one would at 31 m. In the climb of autopilot_test (50 %
            throttle) the view is at its 5.7 deg limit for 62 % of the first 40 s and zooming for 36 %. With the
            glider 20 m up, the horizon is outside the picture at every distance from 19 to 300 m: no bank reference,
            no ground reference for height. Bank and pitch are therefore readable 4 to 5 times farther out than in
            the field, and speed is read from a number.
Evidence:   probe: ./camera (camera.out) runs the repository's CameraRig::update and view_projection on Linux; the
            desk geometry is an assumption stated in the probe. The instrument panel: reading only.
Touches:    pilot practice: D12, D13
Change:     Add a field view: half_height = tan(theta_screen / 2) / m, theta_screen = 2 atan(H / 2D) with H the
            picture height and D the eye distance (two lengths measured with a ruler; default 0.299 m and 0.60 m) and
            m a stated magnification, default 2 (guessed: a compromise between the monitor's 1.55 arcmin per line and
            the eye). Add a key that hides airspeed, height and climb. Keep the present view as the beginner's view.
Test:       unit test on CameraRig::update (scene.cpp builds on Linux): projected span divided by true angular span
            is at most m for d from 5 to 300 m
Effort:     S
Confidence: high for the geometry (the code was run); medium for the consequence for training (judgement)
```

```
ID:         E6
Title:      The roll stick reaches the rudder only inside the PC program, not in the real control chain
Class:      defect
Where:      simulator/src/transmitter.cpp Transmitter::read(), line 106; supervisor/src/supervisor.c has no mix
Now:        channels[YAW] = clamp(channels[YAW] + channels[ROLL], -1, 1) for both airframes, before the supervisor
            software sees the channels.
Reality:    Real chain: transmitter, receiver, supervisor; channel 1 goes to S1 and channel 4 to S3 unchanged
            (supervisor/README.md, channel table). The 50 cm glider has no ailerons (aileron_effectiveness is set
            only for the EasyStar): its roll stick moves nothing unless the transmitter is programmed with a mix,
            which no document asks for. On the EasyStar the real roll stick moves the ailerons alone.
Effect:     EasyStar model from a trimmed glide, roll stick held at 0.35: bank after 1 s is 26.2 deg with ailerons
            alone (the real chain) and 35.4 deg as simulated (+35 %); after 2 s 55 against 71 deg (+29 %); sideslip
            at 1 s 8.6 against 4.4 deg. 50 cm: the stick the pilot learned to steer with has no effect on the real
            glider (by construction of the code; reading).
Evidence:   reading of transmitter.cpp and supervisor.c (transmitter.cpp cannot be run here); probe ./mix (mix.out)
Touches:    pilot practice: D13, D12
Change:     Put the mix where the aircraft will have it. Either the supervisor adds channel 1 to S3 for a glider
            without ailerons (one setting per airframe), or the README instructs a transmitter mix and line 106
            applies to the keyboard only. The ratio (now 1.0) is the owner's choice: ask the owner.
Test:       flight_test sticks_have_the_right_sign with the channels fed as the real transmitter sends them:
            the roll stick alone must roll the 50 cm glider
Effort:     S
Confidence: high on what the code does and on the EasyStar numbers; the owner's intent for the transmitter is unknown
```

```
ID:         E7
Title:      Below 20 frames per second the simulation runs in slow motion without saying so
Class:      defect
Where:      simulator/src/main.cpp run()
Now:        seconds = min(0.05, measured frame time); Flight::advance(seconds). Simulated seconds per real second =
            min(1, 0.05 s * frame rate). The sticks are read once per frame.
Reality:    One second is one second. A stall or a landing flare practised at half speed trains the wrong timing.
Effect:     15 frames/s: 0.75; 10 frames/s: 0.50, so the 50 cm Dutch roll of 0.61 s is seen as 1.22 s. Nothing on
            screen shows it (read). At 20 frames/s and above real time is kept exactly (pending_ms_ carries the
            fraction of a millisecond). Reading the sticks once per frame is harmless: from stick movement to servo
            command, in simulated time, +1.7 ms on average at 60 frames/s (-16.5 to +19.9), -6.8 ms at 30, -15 ms
            at 20, against the 40 ms servo lag.
Evidence:   reading of run(); probe python3 loop_emulation.py (loop_emulation.out), an emulation of the two rules
            above, not a run of the Windows program
Touches:    pilot practice: D13
Change:     Keep the cap, it protects against a stalled window. Show "slow motion x0.5" in the panel whenever the cap
            was active during the last half second. No parameter.
Test:       move the two timing lines into a function and test: frame times in, simulated time and the flag out
Effort:     S
Confidence: high for the arithmetic; not run. Whether the owner's PC ever drops below 20 frames/s is unknown
```

## 3. Sound

- RK4 with a 1 ms step: observed order 4.1 to 4.7 in a banked glide and 3.8 to 4.1 in a spiral dive to 13.9 m/s; position error at 1 ms after 20 s is 3.3e-10 m (50 cm) and 3.6e-10 m (EasyStar), at the round-off floor (`conv.out`).
- Step against the fastest mode: roll subsidence 47.8/s (50 cm) and 32.9/s (EasyStar) at trim; RK4's limit |lambda| dt < 2.785 leaves a factor 58 and 85; in dives to 13.4 and 29.5 m/s a factor 26 and 24; through the stall 34 and 42 (`lin.out`).
- The closed loop does not feel the step: four substeps of 0.25 ms change no value of `holds` by more than 0.05 % of its band (`substeps.out`).
- Quaternion advanced by addition in the stages and normalised once per step: attitude error at 1 ms below the 1e-6 deg resolution of the comparison, order 4 at larger steps (`conv.out`).
- Kinks of `coefficients()`: none crossed in glide and spiral (largest wing angle 6.5 deg); when crossed (throw, stall) the result still converges once the start is not symmetric (`stall_repro.out`).
- Gusts: standard deviation 0.796, 0.799, 0.320 m/s for 0.80, 0.80, 0.32 in the code; correlation follows exp(-lag/2 s); the same recurrence at 0.5 to 20 ms steps gives 0.798 to 0.805 (`gust.out`).
- Sensor noise: every level measured equals the constant in the code within sampling error (gyro 0.0999 deg/s, accelerometer 0.0500 m/s², GNSS 0.206 m, barometer 1.502 Pa, tube 0.500 Pa) (`sens_stats.out`).
- Ground contact once per millisecond at five points: at 2 m/s of sink the glider sinks 2 mm into the ground before the test sees it, and the recorded sink is off by g dt = 0.01 m/s (derivation).
- Order of work in one millisecond is fixed and the rates are as documented: radio 50 Hz, supervisor 200 Hz, inertial sensor and control 200 Hz, autopilot frames 100 Hz (`sched.out`).
- Optimisation level: gcc -O0 and -O3 give identical output in every printed digit (`repro.out`).
- Fractions of a millisecond are carried between frames (`pending_ms_`), so above 20 frames per second simulated time does not drift (reading).

## 4. Not worth modelling yet

- Controls and wind held constant over a step: equivalent to 0.5 ms of delay; after 10 s of sinusoidal elevator, rudder and gust the position is off by 1.1 mm (50 cm) and 12 mm (EasyStar), bank by 0.014 deg (`zoh.out`). It is first order in the step and exceeds the RK4 error by six orders, and is still 1.25 % of the servo lag.
- Servo lag integrated by Euler: effective time constant 39.5 ms for 40 ms (1.3 %) (`zoh.out`).
- Throw phase integrated by Euler: 3.75 mm of position over the 0.3 s (derivation).
- Floating-point contraction: 8.5 cm after 60 s; maths library 1 ulp: 0.4 to 1.3 cm (`repro.out`).
- Servo pulse rounded down on its way through the 11-bit frame: 1 to 1.5 µs, 0.05 to 0.07 deg of surface (`sched.out`).
- GNSS and barometer wander start at zero at power-on: barometer drift over the first 3 min is 8 % below the stationary value (6.95 against 7.55 Pa), 27 % below at 11 min, which is 0.2 m of height (`sens_stats.out`).
- True GNSS latency different from the 120 ms the estimator assumes: 20 to 300 ms changes no verdict (0 of 600 checks each); position error 1.86 m at 20 ms, 2.35 m at 300 ms; attitude error 0.80 to 1.00 deg (`x_gnss.out`).
- Unsteady lift build-up in gusts: about 1 % of the gust variance lies above the Küssner corner near 33 rad/s (derivation).
- Accelerometer rotated with the attitude at the end of the step: at most 0.015 m/s² at 3 rad/s (derivation).
- Motor sound: no audio code exists (reading). The panel shows throttle to 1 % and airspeed to 0.1 m/s, more than sound conveys; at 100 m sound would arrive 0.29 s late. Worth adding only once the panel can be hidden (E5).
- Delay from stick to picture: one frame of sampling, the swap chain (two buffers, vertical sync, no latency limit) and the monitor: an estimated 40 to 70 ms at 60 Hz, against a real radio and servo chain of the same order (estimate, nothing measured). Not separable from E2 until both are measured.
- Camera smoothing of 0.08 s in the pilot's view and the keyboard's 35 % stick at 2.5 per second: not the cases that transfer to the field.

## 5. Leads

1. **`std::normal_distribution` differs between libraries; contraction and maths libraries add to it: confirmed, with a correction.** libstdc++ against libc++ differ from the first draw (`sens_first.out`, `repro.out`). A second cause was not in the lead and acts even with one library: the order of the three draws in `vec3(noise(), noise(), noise())` (g++ against clang++, 84 m after 60 s). Contraction and maths libraries are refuted as material: 8.5 cm and 1.3 cm after 60 s. MSVC was not run; the repository's commit 10f782d states the effect. See E3.
2. **Frame capped at 0.05 s, sticks read once per frame: confirmed** by reading and by `loop_emulation.py`. Slow motion below 20 frames per second (E7); the once-per-frame stick is immaterial.
3. **The pilot's view zooms: confirmed and sharpened.** 57.6 deg within 7.3 m, 5.72 deg beyond 80 m; between them the glider has constant size on screen. A 50 cm glider at 100 m spans 0.29 deg. The view does teach reliance on attitude cues that the field withholds: up to 5 times magnification, no horizon in the picture, and an airspeed number with stall warning (E5, `camera.out`).
4. **No sound: confirmed** (no audio code in `simulator/src`). Placed under "not worth modelling yet" while the panel shows throttle and airspeed.
5. **Quaternion advanced by addition, normalised once per step: confirmed as a description, refuted as a problem** (order 4, attitude error below 1e-6 deg at 1 ms; `conv.out`).
6. **Ground contact tested once per millisecond at five points: confirmed as a description, refuted as a problem** (2 mm and 0.01 m/s at 2 m/s of sink).

Beyond the leads: E1 (symmetric start), E2 (delays), E4 (one seed per verdict), E6 (stick mix).

For other briefs, seen in passing and not pursued: the post-stall slope of about -10/rad in the 3 deg blend is what makes E1 violent (aerodynamics); the throw at 7.5 m/s is 27 % above the 50 cm trim speed of 5.9 m/s, so the glider zooms and stalls at the top, while 6.75 m/s does not (launch); a held -4 deg of elevator took the EasyStar model to an inverted 29.5 m/s dive in the trim search of `lin.c` (stability); the 60 to 160 ms unstable window of the 50 cm roll-rate loop (control).
