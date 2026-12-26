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

## 6. Probes

All sources, scripts and outputs are in `/work/realism-review/E/`. `$WORK` is
`/work/realism-review`, the repository is `/work/AI-glider`. Compile commands are run
from the repository root. Nothing was written inside the repository or inside `$WORK/build`.
Compilers: gcc and g++ 13.3.0, clang 18.1.3 as installed; libc++ 18 was added to the machine with
`apt-get update && apt-get install -y libc++-18-dev libc++abi-18-dev` for the library comparison of E3.
Every run took under three minutes on one thread. "The four libraries" are `$WORK/build/simulator/libglider_flight.a`,
`$WORK/build/sim/libglider_sim.a`, `$WORK/build/supervisor/libsupervisor_logic.a`, `$WORK/build/flight/libflight_software.a`.

Copies of repository sources, each made by a script that prints or allows the difference to be checked:

| Script | Makes | Difference from the repository |
| --- | --- | --- |
| `sh make_aircraft_x.sh /work/AI-glider` | `aircraft_x.c` | `derivative()` not static; one hook call after `coefficients()` |
| `sh make_seeds.sh /work/AI-glider` | `seeds.cpp` from `autopilot_test.cpp` | fixed seeds replaceable; every check printed; a driver instead of `main` |
| `python3 make_flight_x.py /work/AI-glider` | `x/flight.*`, `x/sensors.*` | knobs for delays, pulse latch, substeps, GNSS latency, a trace; defaults reproduce the original byte for byte (`cmp x_baseline.tsv seeds_holds_1_5.tsv`) |
| `python3 make_fixed.py /work/AI-glider` | `fixed/flight.*`, `fixed/sensors.*` | the remedy of E3: `portable_normal` and sequenced draws |

### 6.1 Convergence of the integrator (Sound; E1)

```
gcc -std=c17 -O2 -Isim/include $WORK/E/conv.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/conv
$WORK/E/conv > $WORK/E/conv.out
```
Position, speed and attitude error against a reference at dt = 1/64 ms. The two "stall" blocks start exactly
level and show no convergence; 6.3 explains why.

Output (`conv.out`):

```
50cm glide T=20s  reference: pos (79.424147 82.779534 17.020113) speed 5.911700 bank 0.0022 pitch -5.0648 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   2.259e-03   6.645e-08   1.270e-03   -0.00
   16.000   6.305e-05   4.823e-10   3.528e-05   5.16
    8.000   2.848e-06   9.582e-12   0.000e+00   4.47
    4.000   1.526e-07   1.063e-12   0.000e+00   4.22
    2.000   8.636e-09   1.998e-13   0.000e+00   4.14
    1.000   3.285e-10   2.984e-13   0.000e+00   4.72
    0.500   1.670e-10   2.993e-13   0.000e+00   0.98
    0.250   1.926e-10   3.402e-13   0.000e+00   -0.21
    0.125   1.820e-10   3.997e-13   0.000e+00   0.08
50cm spiral T=20s  reference: pos (10.957705 13.754786 85.394856) speed 13.857479 bank 68.6451 pitch -28.3572 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   3.664e+01   2.688e+00   3.912e+01   -0.00
   16.000   3.659e-06   9.191e-07   5.633e-04   23.26
    8.000   2.597e-07   4.868e-08   2.252e-05   3.82
    4.000   1.509e-08   2.442e-09   2.415e-06   4.11
    2.000   9.447e-10   1.370e-10   0.000e+00   4.00
    1.000   1.241e-10   1.196e-11   0.000e+00   2.93
    0.500   9.510e-11   4.656e-12   0.000e+00   0.38
    0.250   8.761e-11   4.068e-12   0.000e+00   0.12
    0.125   8.407e-11   3.716e-12   0.000e+00   0.06
50cm stall T=4s  reference: pos (7.151581 1.095190 30.879174) speed 13.825567 bank 73.7975 pitch -61.3386 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   2.128e+00   9.709e-03   9.259e+01   -0.00
   16.000   2.087e+00   7.431e-03   9.547e+01   0.03
    8.000   2.064e+00   9.717e-03   9.735e+01   0.02
    4.000   2.126e+00   4.430e-03   9.244e+01   -0.04
    2.000   2.104e+00   6.160e-03   9.402e+01   0.02
    1.000   1.981e-01   6.539e-03   7.629e+00   3.41
    0.500   2.269e-01   7.500e-03   8.766e+00   -0.20
    0.250   2.288e+00   5.787e-03   8.361e+01   -3.33
    0.125   9.139e-02   2.999e-03   3.476e+00   4.65
50cm stall T=10s  reference: pos (8.306633 0.923956 106.404618) speed 14.228879 bank 74.1722 pitch -61.7153 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   2.851e+00   7.017e-02   1.461e+02   -0.00
   16.000   1.926e+00   4.764e-04   1.231e+02   0.57
    8.000   1.949e+00   1.248e-05   1.211e+02   -0.02
    4.000   1.886e+00   3.811e-06   1.266e+02   0.05
    2.000   1.904e+00   7.376e-06   1.248e+02   -0.01
    1.000   1.835e-01   7.930e-06   7.812e+00   3.38
    0.500   2.112e-01   9.102e-06   8.976e+00   -0.20
    0.250   1.819e+00   7.023e-06   1.370e+02   -3.11
    0.125   8.303e-02   3.641e-06   3.560e+00   4.45
50cm throw T=5s  reference: pos (29.088226 -0.000000 3.140148) speed 5.649680 bank -0.0000 pitch 0.5305 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   4.525e-02   6.634e-03   2.321e-02   -0.00
   16.000   4.518e-02   6.545e-03   2.405e-02   0.00
    8.000   4.355e-06   3.309e-06   4.518e-06   13.34
    4.000   4.808e-07   4.172e-07   0.000e+00   3.18
    2.000   3.498e-09   9.420e-09   0.000e+00   7.10
    1.000   1.152e-08   7.279e-09   0.000e+00   -1.72
    0.500   1.445e-09   1.201e-09   0.000e+00   3.00
    0.250   8.288e-10   5.138e-10   0.000e+00   0.80
    0.125   3.957e-10   2.567e-10   0.000e+00   1.07
EasyStar glide T=20s  reference: pos (-35.018023 103.100049 17.263056) speed 8.074389 bank 4.3082 pitch -3.7828 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   6.173e-05   8.107e-08   4.591e-05   -0.00
   16.000   3.002e-06   4.555e-09   0.000e+00   4.36
    8.000   1.645e-07   2.700e-10   0.000e+00   4.19
    4.000   9.888e-09   1.529e-11   0.000e+00   4.06
    2.000   8.946e-10   2.327e-13   0.000e+00   3.47
    1.000   3.576e-10   1.247e-12   0.000e+00   1.32
    0.500   3.203e-10   1.334e-12   0.000e+00   0.16
    0.250   3.122e-10   1.148e-12   0.000e+00   0.04
    0.125   2.817e-10   1.203e-12   0.000e+00   0.15
EasyStar spiral T=20s  reference: pos (6.926769 42.125671 37.462971) speed 13.345785 bank 43.5696 pitch -13.6614 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   2.051e-05   8.809e-08   3.950e-05   -0.00
   16.000   1.089e-06   2.842e-09   0.000e+00   4.24
    8.000   6.263e-08   1.272e-10   0.000e+00   4.12
    4.000   3.571e-09   7.736e-12   0.000e+00   4.13
    2.000   9.333e-11   1.517e-11   1.708e-06   5.26
    1.000   2.054e-10   1.551e-11   0.000e+00   -1.14
    0.500   2.133e-10   1.529e-11   0.000e+00   -0.05
    0.250   2.085e-10   1.495e-11   0.000e+00   0.03
    0.125   1.978e-10   1.401e-11   0.000e+00   0.08
EasyStar stall T=4s  reference: pos (30.164547 -4.407608 8.437349) speed 10.754059 bank -74.1421 pitch -39.4980 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   5.883e+00   2.211e+00   1.681e+02   -0.00
   16.000   1.178e+01   8.703e-01   1.047e+02   -1.00
    8.000   1.172e+01   8.970e-01   1.042e+02   0.01
    4.000   9.627e+00   1.544e+00   7.199e+01   0.28
    2.000   1.606e+01   1.545e+00   1.099e+02   -0.74
    1.000   1.181e+01   8.715e-01   1.047e+02   0.44
    0.500   4.406e+00   8.817e-01   3.670e+01   1.42
    0.250   4.323e+00   8.630e-01   3.612e+01   0.03
    0.125   5.193e-01   1.729e-01   4.536e+00   3.06
EasyStar stall T=10s  reference: pos (26.260351 0.287893 26.991170) speed 11.490181 bank -71.1467 pitch -20.3478 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   2.183e+00   1.236e-01   1.323e+02   -0.00
   16.000   2.764e+00   4.282e-01   1.790e+02   -0.34
    8.000   2.706e+00   4.349e-01   1.796e+02   0.03
    4.000   7.502e+00   3.492e-01   7.463e+01   -1.47
    2.000   7.184e+00   3.436e-01   1.648e+02   0.06
    1.000   2.801e+00   4.258e-01   1.789e+02   1.36
    0.500   3.323e+00   4.260e-01   3.984e+01   -0.25
    0.250   3.277e+00   4.261e-01   3.925e+01   0.02
    0.125   3.252e-01   4.135e-02   4.907e+00   3.33
EasyStar throw T=5s  reference: pos (39.671433 0.000000 5.195592) speed 8.847691 bank 0.0000 pitch -1.9446 deg
    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)
   32.000   7.080e-02   4.487e-03   3.175e-02   -0.00
   16.000   7.076e-02   4.519e-03   3.159e-02   0.00
    8.000   3.669e-09   8.055e-11   0.000e+00   24.20
    4.000   2.282e-10   2.965e-12   0.000e+00   4.01
    2.000   1.745e-11   1.647e-12   0.000e+00   3.71
    1.000   4.903e-12   1.922e-12   0.000e+00   1.83
    0.500   3.999e-12   1.913e-12   0.000e+00   0.29
    0.250   4.562e-12   1.958e-12   0.000e+00   -0.19
    0.125   4.764e-12   1.897e-12   0.000e+00   -0.06
```

### 6.2 Modes, margin to the stability limit, kinks crossed, twin flights (Sound; E1)

```
sh make_aircraft_x.sh /work/AI-glider
gcc -std=c17 -O2 -Isim/include -I$WORK/E $WORK/E/lin.c $WORK/E/aircraft_x.c -lm -o $WORK/E/lin
$WORK/E/lin > $WORK/E/lin.raw && python3 $WORK/E/eig.py $WORK/E/lin.raw > $WORK/E/lin.out
# RK4 limit on the negative real axis: bisection of |1 + z + z^2/2 + z^3/6 + z^4/24| = 1 between -3 and -2 (the python lines in make_report.sh)
```

Output (`rk4_limit.out`):

```
RK4 stability limit on the negative real axis, by bisection of |1+z+z^2/2+z^3/6+z^4/24| = 1: z = -2.7853
```


Output (`lin.out`):

```
CASE 50cm_glide_elev+0 speed 5.9048 sink 0.8554 bank_deg 0.000 pitch_deg -5.070 residual 1.336e-12
    real -47.8076 /s: time constant 0.0209 s
    oscillation -25.111 +- 9.216j /s: period 0.682 s, damping ratio 0.939
    oscillation -2.770 +- 10.253j /s: period 0.613 s, damping ratio 0.261
    oscillation -0.225 +- 1.490j /s: period 4.217 s, damping ratio 0.149
    real -0.4373 /s: time constant 2.2866 s
    fastest |lambda| = 47.81 /s -> RK4 stability limit dt < 58.3 ms; margin of the 1 ms step: factor 58; |lambda| dt = 0.0478
CASE 50cm_glide_elev-2 speed 7.5277 sink 1.2472 bank_deg -0.000 pitch_deg -9.758 residual 1.348e-12
    real -60.6233 /s: time constant 0.0165 s
    oscillation -32.121 +- 10.093j /s: period 0.623 s, damping ratio 0.954
    oscillation -3.183 +- 12.591j /s: period 0.499 s, damping ratio 0.245
    oscillation -0.212 +- 1.132j /s: period 5.550 s, damping ratio 0.184
    real -0.4731 /s: time constant 2.1138 s
    fastest |lambda| = 60.62 /s -> RK4 stability limit dt < 45.9 ms; margin of the 1 ms step: factor 46; |lambda| dt = 0.0606
CASE 50cm_glide_elev-4 speed 13.3736 sink 4.6555 bank_deg 0.000 pitch_deg -24.422 residual 1.480e-12
    real -107.2103 /s: time constant 0.0093 s
    oscillation -56.980 +- 14.457j /s: period 0.435 s, damping ratio 0.969
    oscillation -5.342 +- 21.275j /s: period 0.295 s, damping ratio 0.244
    oscillation -0.262 +- 0.555j /s: period 11.322 s, damping ratio 0.427
    real -0.4769 /s: time constant 2.0970 s
    fastest |lambda| = 107.21 /s -> RK4 stability limit dt < 26.0 ms; margin of the 1 ms step: factor 26; |lambda| dt = 0.1072
CASE 50cm_glide_elev-6 speed 11.3109 sink 2.9604 bank_deg 180.000 pitch_deg -7.110 residual 2.747e-12
    real -90.6197 /s: time constant 0.0110 s
    oscillation -48.002 +- 8.767j /s: period 0.717 s, damping ratio 0.984
    oscillation -4.762 +- 16.861j /s: period 0.373 s, damping ratio 0.272
    oscillation -0.230 +- 0.716j /s: period 8.779 s, damping ratio 0.306
    real +0.1969 /s: time to double 3.5208 s
    fastest |lambda| = 90.62 /s -> RK4 stability limit dt < 30.7 ms; margin of the 1 ms step: factor 31; |lambda| dt = 0.0906
KINKS 50cm glide             T=  20s: stall-kink crossings     0, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.000 s, largest wing alpha 6.06 deg
KINKS 50cm spiral rudder 5   T=  20s: stall-kink crossings     0, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.000 s, largest wing alpha 6.47 deg
KINKS 50cm stall elev +12    T=  10s: stall-kink crossings    71, plate-clamp crossings    0, time with a panel in the 3-deg blend 9.850 s, largest wing alpha 19.12 deg
KINKS 50cm throw 7.5 m/s     T=   5s: stall-kink crossings    24, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.375 s, largest wing alpha 8.78 deg
TWINS 50cm stall elev +12 (start bank 0.0 deg)
   t_s   speed   bank_a_deg  wing_alpha_max_deg  |d bank|_deg   |d rates|
   0.10   5.843     0.0000    12.235    2.213e-09   9.061e-10
   0.20   5.674     0.0000    11.648    4.324e-09   5.131e-10
   0.30   5.605     0.0000    11.347    1.557e-06   2.315e-06
   0.40   5.603     0.0000    11.415    4.829e-03   7.073e-03
   0.50   5.670     0.0000    11.240    4.752e+00   2.688e+00
   0.60   5.790     0.0976    11.231    2.263e+01   3.343e+00
   0.70   5.910    12.0428    18.552    2.887e+01   8.859e-01
   0.80   6.021    31.1127    19.022    2.626e+01   9.347e-01
   0.90   6.163    48.9124    18.171    2.311e+01   6.847e-01
   1.00   6.358    64.9952    16.956    1.975e+01   5.640e-01
   1.10   6.626    79.2846    15.470    1.577e+01   5.913e-01
   1.20   6.976    91.2130    14.063    9.745e+00   7.415e-01
   1.30   7.407    99.5425    12.744    3.917e-01   6.614e-01
   1.40   7.906   101.1551    11.916    1.075e+01   3.812e-01
   1.50   8.445    94.6643    12.246    1.630e+01   7.804e-01
   1.60   8.993    84.2358    12.877    1.853e+01   8.967e-01
   1.70   9.522    70.5878    13.528    1.186e+01   6.150e-01
   1.80  10.008    60.8016    13.923    3.284e+00   2.762e-01
   1.90  10.441    57.3802    14.033    2.671e+00   2.029e-01
   2.00  10.817    58.7650    14.065    6.026e+00   1.839e-01
   2.10  11.137    63.0306    14.054    7.360e+00   1.379e-01
   2.20  11.413    68.6634    13.974    6.678e+00   1.229e-01
   2.30  11.660    74.1187    13.843    4.024e+00   1.319e-01
   2.40  11.893    77.8060    13.678    2.821e-01   9.530e-02
   2.50  12.119    78.6605    13.577    3.025e+00   1.276e-01
   2.60  12.338    76.7307    13.576    4.328e+00   1.806e-01
   2.70  12.545    73.3981    13.641    3.221e+00   1.747e-01
   2.80  12.732    70.6213    13.716    8.276e-01   1.329e-01
   2.90  12.894    69.6451    13.766    1.322e+00   8.219e-02
   3.00  13.033    70.4686    13.777    2.356e+00   5.136e-02
TWINS 50cm glide neutral (start bank 0.0 deg)
   t_s   speed   bank_a_deg  wing_alpha_max_deg  |d bank|_deg   |d rates|
   0.10   5.893    -0.0000     4.769    1.173e-09   6.328e-12
   0.20   5.788    -0.0000     5.402    1.047e-09   3.811e-11
   0.30   5.688     0.0000     5.621    9.057e-10   4.698e-11
   0.40   5.598     0.0000     5.806    8.466e-10   4.205e-11
   0.50   5.518     0.0000     5.978    8.564e-10   3.115e-11
   0.60   5.451    -0.0000     6.131    8.775e-10   2.188e-11
   0.70   5.398    -0.0000     6.260    8.691e-10   2.041e-11
   0.80   5.358    -0.0000     6.359    8.282e-10   2.449e-11
   0.90   5.333    -0.0000     6.425    7.753e-10   2.753e-11
   1.00   5.323    -0.0000     6.456    7.303e-10   2.744e-11
   1.10   5.327    -0.0000     6.452    6.996e-10   2.504e-11
   1.20   5.344    -0.0000     6.414    6.775e-10   2.209e-11
   1.30   5.374    -0.0000     6.345    6.550e-10   2.006e-11
   1.40   5.414    -0.0000     6.251    6.272e-10   1.928e-11
   1.50   5.464    -0.0000     6.136    5.951e-10   1.900e-11
   1.60   5.522    -0.0000     6.007    5.626e-10   1.843e-11
   1.70   5.586    -0.0000     5.867    5.331e-10   1.730e-11
   1.80   5.654    -0.0000     5.724    5.071e-10   1.588e-11
   1.90   5.725    -0.0000     5.581    4.830e-10   1.458e-11
   2.00   5.796    -0.0000     5.442    4.594e-10   1.360e-11
   2.10   5.866    -0.0000     5.310    4.357e-10   1.287e-11
   2.20   5.934    -0.0000     5.187    4.127e-10   1.219e-11
   2.30   5.999    -0.0000     5.076    3.911e-10   1.147e-11
   2.40   6.058    -0.0000     4.977    3.713e-10   1.071e-11
   2.50   6.111    -0.0000     4.890    3.529e-10   1.002e-11
   2.60   6.158    -0.0000     4.818    3.356e-10   9.431e-12
   2.70   6.197    -0.0000     4.758    3.192e-10   8.939e-12
   2.80   6.227    -0.0000     4.712    3.038e-10   8.494e-12
   2.90   6.250    -0.0000     4.679    2.894e-10   8.070e-12
   3.00   6.264    -0.0000     4.659    2.761e-10   7.668e-12
CASE EasyStar_glide_elev+0 speed 8.1613 sink 0.8292 bank_deg -0.000 pitch_deg -4.020 residual 2.669e-12
    real -32.9226 /s: time constant 0.0304 s
    oscillation -8.756 +- 5.889j /s: period 1.067 s, damping ratio 0.830
    oscillation -1.094 +- 4.733j /s: period 1.328 s, damping ratio 0.225
    oscillation -0.103 +- 0.968j /s: period 6.488 s, damping ratio 0.105
    real -0.0502 /s: time constant 19.9228 s
    fastest |lambda| = 32.92 /s -> RK4 stability limit dt < 84.6 ms; margin of the 1 ms step: factor 85; |lambda| dt = 0.0329
CASE EasyStar_glide_elev-2 speed 11.3506 sink 1.5273 bank_deg -0.000 pitch_deg -9.579 residual 2.682e-12
    real -45.6449 /s: time constant 0.0219 s
    oscillation -12.147 +- 7.642j /s: period 0.822 s, damping ratio 0.846
    oscillation -1.253 +- 6.341j /s: period 0.991 s, damping ratio 0.194
    oscillation -0.113 +- 0.660j /s: period 9.513 s, damping ratio 0.168
    real -0.1372 /s: time constant 7.2884 s
    fastest |lambda| = 45.64 /s -> RK4 stability limit dt < 61.0 ms; margin of the 1 ms step: factor 61; |lambda| dt = 0.0456
CASE EasyStar_glide_elev-4 speed 29.4882 sink 18.3663 bank_deg 180.000 pitch_deg -32.369 residual 6.899e-12
    real -118.1606 /s: time constant 0.0085 s
    oscillation -31.481 +- 18.094j /s: period 0.347 s, damping ratio 0.867
    oscillation -3.039 +- 15.607j /s: period 0.403 s, damping ratio 0.191
    oscillation -0.214 +- 0.134j /s: period 46.941 s, damping ratio 0.848
    real -0.1643 /s: time constant 6.0868 s
    fastest |lambda| = 118.16 /s -> RK4 stability limit dt < 23.6 ms; margin of the 1 ms step: factor 24; |lambda| dt = 0.1182
CASE EasyStar_glide_elev-6 speed 15.3337 sink 3.1530 bank_deg -144.270 pitch_deg -4.635 residual 7.047e+00
    real -61.4990 /s: time constant 0.0163 s
    oscillation -16.393 +- 8.968j /s: period 0.701 s, damping ratio 0.877
    oscillation -1.671 +- 7.902j /s: period 0.795 s, damping ratio 0.207
    oscillation -0.123 +- 0.729j /s: period 8.621 s, damping ratio 0.167
    oscillation -0.048 +- 0.249j /s: period 25.192 s, damping ratio 0.188
    real +0.1376 /s: time to double 5.0381 s
    fastest |lambda| = 61.50 /s -> RK4 stability limit dt < 45.3 ms; margin of the 1 ms step: factor 45; |lambda| dt = 0.0615
KINKS EasyStar glide         T=  20s: stall-kink crossings     0, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.000 s, largest wing alpha 4.75 deg
KINKS EasyStar spiral rudder 5 T=  20s: stall-kink crossings     0, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.000 s, largest wing alpha 4.96 deg
KINKS EasyStar stall elev +12 T=  10s: stall-kink crossings   268, plate-clamp crossings    0, time with a panel in the 3-deg blend 3.669 s, largest wing alpha 20.36 deg
KINKS EasyStar throw 7.5 m/s T=   5s: stall-kink crossings     0, plate-clamp crossings    0, time with a panel in the 3-deg blend 0.000 s, largest wing alpha 5.80 deg
TWINS EasyStar stall elev +12 (start bank 0.0 deg)
   t_s   speed   bank_a_deg  wing_alpha_max_deg  |d bank|_deg   |d rates|
   0.10   7.912    -0.0000     5.760    1.690e-09   4.064e-11
   0.20   7.785     0.0000     9.859    1.659e-09   4.098e-11
   0.30   7.604     0.0000    14.415    1.362e-09   3.987e-11
   0.40   7.424     0.0000    14.280    1.175e-09   3.502e-11
   0.50   7.316     0.0000    12.779    1.047e-09   4.243e-11
   0.60   7.294     0.0000    11.562    9.589e-10   5.020e-11
   0.70   7.348     0.0000    10.935    9.015e-10   5.500e-11
   0.80   7.470     0.0000    10.364    7.913e-09   7.645e-09
   0.90   7.646     0.0000     9.292    4.523e-06   5.588e-06
   1.00   7.827     0.0000     7.969    9.662e-03   1.404e-02
   1.10   7.958     0.0000     8.392    1.183e-01   8.208e-02
   1.20   8.050     0.0000    12.327    5.625e+00   1.660e+00
   1.30   8.107     0.0000    12.879    1.595e+01   1.966e+00
   1.40   8.204     0.0000    11.297    2.671e+01   2.012e+00
   1.50   8.370     0.0002     8.703    3.675e+01   1.879e+00
   1.60   8.526     0.0020     6.477    4.557e+01   1.750e+00
   1.70   8.622     0.0019     7.862    5.328e+01   1.819e+00
   1.80   8.650    -0.0059    11.889    6.018e+01   1.826e+00
   1.90   8.615    -0.0146    12.759    6.622e+01   2.261e+00
   2.00   8.618    -0.0165    11.001    7.141e+01   2.556e+00
   2.10   8.690    -0.2733     8.378    7.602e+01   2.427e+00
   2.20   8.734    -0.6218     6.657    7.951e+01   1.838e+00
   2.30   8.710    -0.5577     8.603    8.067e+01   1.461e+00
   2.40   8.603     3.5262    18.353    7.139e+01   2.087e+00
   2.50   8.429    14.2397    20.331    5.179e+01   2.813e+00
   2.60   8.282    25.8670    19.065    3.145e+01   2.808e+00
   2.70   8.187    36.6626    17.546    1.326e+01   2.559e+00
   2.80   8.144    46.3244    16.680    2.130e+00   2.341e+00
   2.90   8.158    55.0467    16.104    1.495e+01   2.192e+00
   3.00   8.233    62.9301    15.454    2.543e+01   2.082e+00
TWINS EasyStar glide neutral (start bank 0.0 deg)
   t_s   speed   bank_a_deg  wing_alpha_max_deg  |d bank|_deg   |d rates|
   0.10   7.926    -0.0000     3.444    1.694e-09   3.898e-11
   0.20   7.858    -0.0000     4.086    1.683e-09   1.958e-11
   0.30   7.795     0.0000     4.327    1.565e-09   2.429e-11
   0.40   7.734     0.0000     4.421    1.437e-09   3.526e-11
   0.50   7.679    -0.0000     4.481    1.328e-09   4.661e-11
   0.60   7.629     0.0000     4.539    1.254e-09   5.449e-11
   0.70   7.585    -0.0000     4.598    1.223e-09   5.754e-11
   0.80   7.547    -0.0000     4.654    1.232e-09   5.590e-11
   0.90   7.517    -0.0000     4.702    1.270e-09   5.059e-11
   1.00   7.493    -0.0000     4.741    1.325e-09   4.311e-11
   1.10   7.477    -0.0000     4.769    1.384e-09   3.501e-11
   1.20   7.467    -0.0000     4.785    1.435e-09   2.770e-11
   1.30   7.465    -0.0000     4.789    1.470e-09   2.236e-11
   1.40   7.469    -0.0000     4.782    1.486e-09   1.988e-11
   1.50   7.481    -0.0000     4.764    1.483e-09   2.042e-11
   1.60   7.498    -0.0000     4.736    1.465e-09   2.313e-11
   1.70   7.522    -0.0000     4.697    1.435e-09   2.683e-11
   1.80   7.552     0.0000     4.650    1.401e-09   3.057e-11
   1.90   7.587     0.0000     4.594    1.367e-09   3.364e-11
   2.00   7.627     0.0000     4.532    1.338e-09   3.562e-11
   2.10   7.671     0.0000     4.465    1.316e-09   3.629e-11
   2.20   7.719     0.0000     4.392    1.303e-09   3.570e-11
   2.30   7.770     0.0000     4.317    1.297e-09   3.409e-11
   2.40   7.824     0.0000     4.239    1.296e-09   3.183e-11
   2.50   7.880     0.0000     4.160    1.297e-09   2.935e-11
   2.60   7.938     0.0000     4.081    1.297e-09   2.707e-11
   2.70   7.996     0.0000     4.003    1.295e-09   2.533e-11
   2.80   8.055     0.0000     3.926    1.288e-09   2.429e-11
   2.90   8.113     0.0000     3.851    1.277e-09   2.396e-11
   3.00   8.171     0.0000     3.779    1.262e-09   2.417e-11
FROZEN POINTS THROUGH THE STALL, 50cm: t_s, largest |lambda| /s, largest real part /s (time to double, ms)
   t=0.05 speed=5.9330 bank=   1.990 |lambda|max=    47.6  max Re=   +0.00
   t=0.10 speed=5.8434 bank=   2.169 |lambda|max=    26.8  max Re=  +15.03  (doubles in 46 ms)
   t=0.15 speed=5.7456 bank=   2.451 |lambda|max=    27.5  max Re=   +0.54  (doubles in 1284 ms)
   t=0.20 speed=5.6737 bank=   2.516 |lambda|max=    27.2  max Re=  +27.17  (doubles in 26 ms)
   t=0.25 speed=5.6240 bank=   4.820 |lambda|max=    28.8  max Re=   -0.06
   t=0.30 speed=5.5751 bank=  12.590 |lambda|max=    31.4  max Re=   -0.13
   t=0.35 speed=5.5319 bank=  21.922 |lambda|max=    31.3  max Re=   -0.08
   t=0.40 speed=5.5005 bank=  31.299 |lambda|max=    31.1  max Re=   -0.09
   t=0.45 speed=5.4866 bank=  40.367 |lambda|max=    34.5  max Re=   +0.20  (doubles in 3516 ms)
   t=0.50 speed=5.4942 bank=  49.005 |lambda|max=    34.4  max Re=   +0.11  (doubles in 6580 ms)
   t=0.55 speed=5.5266 bank=  57.110 |lambda|max=    34.5  max Re=   +0.00
   t=0.60 speed=5.5861 bank=  64.660 |lambda|max=    35.9  max Re=   +0.30  (doubles in 2304 ms)
   t=0.65 speed=5.6744 bank=  71.669 |lambda|max=    36.4  max Re=   +0.17  (doubles in 4134 ms)
   t=0.70 speed=5.7920 bank=  78.115 |lambda|max=    36.0  max Re=   +0.58  (doubles in 1202 ms)
   t=0.75 speed=5.9380 bank=  83.996 |lambda|max=    37.4  max Re=   +0.55  (doubles in 1267 ms)
   t=0.80 speed=6.1115 bank=  89.264 |lambda|max=    38.5  max Re=   +0.53  (doubles in 1305 ms)
   t=0.85 speed=6.3106 bank=  94.011 |lambda|max=    38.0  max Re=   +1.26  (doubles in 549 ms)
   t=0.90 speed=6.5336 bank=  98.065 |lambda|max=    39.4  max Re=   +1.56  (doubles in 444 ms)
   t=0.95 speed=6.7778 bank= 100.943 |lambda|max=    37.8  max Re=   +5.77  (doubles in 120 ms)
   t=1.00 speed=7.0402 bank= 102.245 |lambda|max=    40.1  max Re=   +5.54  (doubles in 125 ms)
   t=1.05 speed=7.3173 bank= 101.406 |lambda|max=    41.7  max Re=   +5.43  (doubles in 128 ms)
   t=1.10 speed=7.6043 bank=  98.256 |lambda|max=    43.5  max Re=   +5.45  (doubles in 127 ms)
   t=1.15 speed=7.8967 bank=  93.438 |lambda|max=    44.4  max Re=   +6.48  (doubles in 107 ms)
   t=1.20 speed=8.1902 bank=  88.251 |lambda|max=    49.9  max Re=   +3.09  (doubles in 224 ms)
   t=1.25 speed=8.4821 bank=  82.705 |lambda|max=    51.7  max Re=   +3.43  (doubles in 202 ms)
   t=1.30 speed=8.7692 bank=  76.196 |lambda|max=    53.5  max Re=   +3.92  (doubles in 177 ms)
   t=1.35 speed=9.0472 bank=  69.712 |lambda|max=    55.3  max Re=   +4.61  (doubles in 150 ms)
   t=1.40 speed=9.3137 bank=  64.408 |lambda|max=    57.0  max Re=   +5.24  (doubles in 132 ms)
   t=1.45 speed=9.5677 bank=  60.690 |lambda|max=    61.2  max Re=   +2.27  (doubles in 305 ms)
   t=1.50 speed=9.8084 bank=  58.490 |lambda|max=    62.8  max Re=   +2.30  (doubles in 301 ms)
   t=1.55 speed=10.0352 bank=  57.628 |lambda|max=    64.1  max Re=   +2.25  (doubles in 308 ms)
   t=1.60 speed=10.2480 bank=  57.789 |lambda|max=    65.4  max Re=   +2.14  (doubles in 324 ms)
   t=1.65 speed=10.4467 bank=  58.710 |lambda|max=    66.6  max Re=   +2.02  (doubles in 343 ms)
   t=1.70 speed=10.6316 bank=  60.241 |lambda|max=    67.7  max Re=   +1.94  (doubles in 357 ms)
   t=1.75 speed=10.8033 bank=  62.279 |lambda|max=    68.8  max Re=   +1.94  (doubles in 357 ms)
   t=1.80 speed=10.9631 bank=  64.706 |lambda|max=    69.8  max Re=   +2.05  (doubles in 339 ms)
   t=1.85 speed=11.1127 bank=  67.363 |lambda|max=    70.8  max Re=   +2.22  (doubles in 312 ms)
   t=1.90 speed=11.2539 bank=  70.064 |lambda|max=    71.7  max Re=   +2.43  (doubles in 285 ms)
   t=1.95 speed=11.3886 bank=  72.621 |lambda|max=    72.6  max Re=   +2.64  (doubles in 262 ms)
   t=2.00 speed=11.5185 bank=  74.857 |lambda|max=    70.3  max Re=   +6.05  (doubles in 114 ms)
   t=2.05 speed=11.6451 bank=  76.567 |lambda|max=    71.1  max Re=   +6.26  (doubles in 111 ms)
   t=2.10 speed=11.7693 bank=  77.648 |lambda|max=    72.0  max Re=   +6.46  (doubles in 107 ms)
   t=2.15 speed=11.8913 bank=  78.043 |lambda|max=    72.8  max Re=   +6.64  (doubles in 104 ms)
   t=2.20 speed=12.0113 bank=  77.755 |lambda|max=    73.6  max Re=   +6.81  (doubles in 102 ms)
   t=2.25 speed=12.1286 bank=  76.872 |lambda|max=    74.4  max Re=   +6.96  (doubles in 100 ms)
   t=2.30 speed=12.2428 bank=  75.561 |lambda|max=    75.1  max Re=   +7.10  (doubles in 98 ms)
   t=2.35 speed=12.3529 bank=  74.039 |lambda|max=    75.8  max Re=   +7.20  (doubles in 96 ms)
   t=2.40 speed=12.4581 bank=  72.538 |lambda|max=    76.4  max Re=   +7.25  (doubles in 96 ms)
   t=2.45 speed=12.5578 bank=  71.265 |lambda|max=    77.0  max Re=   +7.25  (doubles in 96 ms)
   t=2.50 speed=12.6514 bank=  70.363 |lambda|max=    77.5  max Re=   +7.19  (doubles in 96 ms)
   t=2.55 speed=12.7387 bank=  69.904 |lambda|max=    77.9  max Re=   +7.08  (doubles in 98 ms)
   t=2.60 speed=12.8198 bank=  69.886 |lambda|max=    78.3  max Re=   +6.94  (doubles in 100 ms)
   t=2.65 speed=12.8948 bank=  70.252 |lambda|max=    78.7  max Re=   +6.80  (doubles in 102 ms)
   t=2.70 speed=12.9642 bank=  70.910 |lambda|max=    79.0  max Re=   +6.70  (doubles in 103 ms)
   t=2.75 speed=13.0289 bank=  71.747 |lambda|max=    79.3  max Re=   +6.67  (doubles in 104 ms)
   t=2.80 speed=13.0894 bank=  72.649 |lambda|max=    79.7  max Re=   +6.71  (doubles in 103 ms)
   t=2.85 speed=13.1466 bank=  73.509 |lambda|max=    80.1  max Re=   +6.83  (doubles in 101 ms)
   t=2.90 speed=13.2011 bank=  74.238 |lambda|max=    80.5  max Re=   +7.01  (doubles in 99 ms)
   t=2.95 speed=13.2535 bank=  74.772 |lambda|max=    80.9  max Re=   +7.21  (doubles in 96 ms)
   t=3.00 speed=13.3041 bank=  75.074 |lambda|max=    81.3  max Re=   +7.42  (doubles in 93 ms)
   worst |lambda| = 81.3 /s at t=3.0 -> RK4 limit 34.3 ms, margin of 1 ms: factor 34.3
   worst growth = 27.2 /s at t=0.2 -> doubling time 25.5 ms
FROZEN POINTS THROUGH THE STALL, EasyStar: t_s, largest |lambda| /s, largest real part /s (time to double, ms)
   t=0.05 speed=7.9573 bank=   1.998 |lambda|max=    32.0  max Re=   -0.00
   t=0.10 speed=7.9116 bank=   1.988 |lambda|max=    31.8  max Re=   +0.00
   t=0.15 speed=7.8532 bank=   1.974 |lambda|max=    31.6  max Re=   +0.02
   t=0.20 speed=7.7846 bank=   2.051 |lambda|max=    66.9  max Re=  +66.92  (doubles in 10 ms)
   t=0.25 speed=7.7015 bank=   2.857 |lambda|max=    14.2  max Re=   +0.01
   t=0.30 speed=7.6042 bank=   3.394 |lambda|max=    14.2  max Re=   +0.08  (doubles in 8477 ms)
   t=0.35 speed=7.5076 bank=   3.645 |lambda|max=    14.1  max Re=   +0.45  (doubles in 1544 ms)
   t=0.40 speed=7.4232 bank=   3.755 |lambda|max=    14.0  max Re=   +0.55  (doubles in 1261 ms)
   t=0.45 speed=7.3577 bank=   3.797 |lambda|max=    13.9  max Re=   +0.58  (doubles in 1205 ms)
   t=0.50 speed=7.3136 bank=   3.808 |lambda|max=    13.7  max Re=   +0.56  (doubles in 1228 ms)
   t=0.55 speed=7.2912 bank=   3.804 |lambda|max=    13.7  max Re=   +0.54  (doubles in 1286 ms)
   t=0.60 speed=7.2896 bank=   3.794 |lambda|max=    13.7  max Re=   +0.51  (doubles in 1357 ms)
   t=0.65 speed=7.3073 bank=   3.779 |lambda|max=    13.7  max Re=   +0.49  (doubles in 1429 ms)
   t=0.70 speed=7.3431 bank=   3.791 |lambda|max=    30.2  max Re=  +30.19  (doubles in 23 ms)
   t=0.75 speed=7.3955 bank=   4.307 |lambda|max=    40.6  max Re=  +40.62  (doubles in 17 ms)
   t=0.80 speed=7.4504 bank=   6.955 |lambda|max=    22.4  max Re=   +0.34  (doubles in 2054 ms)
   t=0.85 speed=7.5105 bank=  11.122 |lambda|max=    22.5  max Re=   +0.30  (doubles in 2286 ms)
   t=0.90 speed=7.5760 bank=  15.741 |lambda|max=    22.7  max Re=   +0.29  (doubles in 2408 ms)
   t=0.95 speed=7.6454 bank=  20.471 |lambda|max=    22.8  max Re=   +0.28  (doubles in 2452 ms)
   t=1.00 speed=7.7181 bank=  25.210 |lambda|max=    22.9  max Re=   +0.28  (doubles in 2455 ms)
   t=1.05 speed=7.7948 bank=  29.908 |lambda|max=    23.0  max Re=   +0.28  (doubles in 2458 ms)
   t=1.10 speed=7.8768 bank=  34.521 |lambda|max=    23.2  max Re=   +0.28  (doubles in 2499 ms)
   t=1.15 speed=7.9659 bank=  39.002 |lambda|max=    23.7  max Re=   +0.29  (doubles in 2359 ms)
   t=1.20 speed=8.0638 bank=  43.303 |lambda|max=    23.9  max Re=   +0.27  (doubles in 2560 ms)
   t=1.25 speed=8.1714 bank=  47.392 |lambda|max=    23.4  max Re=   +0.37  (doubles in 1892 ms)
   t=1.30 speed=8.2895 bank=  51.232 |lambda|max=    23.7  max Re=   +0.34  (doubles in 2066 ms)
   t=1.35 speed=8.4182 bank=  54.792 |lambda|max=    24.0  max Re=   +0.30  (doubles in 2300 ms)
   t=1.40 speed=8.5572 bank=  58.061 |lambda|max=    22.5  max Re=   +0.44  (doubles in 1561 ms)
   t=1.45 speed=8.7061 bank=  61.001 |lambda|max=    22.8  max Re=   +0.41  (doubles in 1699 ms)
   t=1.50 speed=8.8644 bank=  63.604 |lambda|max=    23.3  max Re=   +0.38  (doubles in 1809 ms)
   t=1.55 speed=9.0310 bank=  65.926 |lambda|max=    23.9  max Re=   +0.37  (doubles in 1862 ms)
   t=1.60 speed=9.2052 bank=  68.032 |lambda|max=    24.5  max Re=   +0.37  (doubles in 1852 ms)
   t=1.65 speed=9.3866 bank=  69.983 |lambda|max=    22.4  max Re=   +0.81  (doubles in 860 ms)
   t=1.70 speed=9.5750 bank=  71.804 |lambda|max=    23.1  max Re=   +0.87  (doubles in 794 ms)
   t=1.75 speed=9.7704 bank=  73.480 |lambda|max=    23.7  max Re=   +0.93  (doubles in 744 ms)
   t=1.80 speed=9.9725 bank=  74.969 |lambda|max=    24.3  max Re=   +0.97  (doubles in 715 ms)
   t=1.85 speed=10.1814 bank=  76.204 |lambda|max=    24.9  max Re=   +0.87  (doubles in 799 ms)
   t=1.90 speed=10.3968 bank=  77.134 |lambda|max=    21.8  max Re=   +6.93  (doubles in 100 ms)
   t=1.95 speed=10.6189 bank=  77.648 |lambda|max=    22.0  max Re=   +7.79  (doubles in 89 ms)
   t=2.00 speed=10.8479 bank=  77.299 |lambda|max=    29.0  max Re=  +28.98  (doubles in 24 ms)
   t=2.05 speed=11.0792 bank=  74.490 |lambda|max=    44.4  max Re=   +0.19  (doubles in 3741 ms)
   t=2.10 speed=11.3089 bank=  70.005 |lambda|max=    45.3  max Re=   +0.19  (doubles in 3606 ms)
   t=2.15 speed=11.5328 bank=  65.167 |lambda|max=    46.2  max Re=   +0.20  (doubles in 3531 ms)
   t=2.20 speed=11.7459 bank=  60.393 |lambda|max=    47.0  max Re=   +0.20  (doubles in 3495 ms)
   t=2.25 speed=11.9445 bank=  55.903 |lambda|max=    47.8  max Re=   +0.20  (doubles in 3488 ms)
   t=2.30 speed=12.1253 bank=  51.823 |lambda|max=    48.6  max Re=   +0.20  (doubles in 3502 ms)
   t=2.35 speed=12.2850 bank=  48.212 |lambda|max=    49.2  max Re=   +0.20  (doubles in 3532 ms)
   t=2.40 speed=12.4208 bank=  45.086 |lambda|max=    49.8  max Re=   +0.19  (doubles in 3578 ms)
   t=2.45 speed=12.5300 bank=  42.436 |lambda|max=    50.2  max Re=   +0.19  (doubles in 3642 ms)
   t=2.50 speed=12.6102 bank=  40.244 |lambda|max=    50.5  max Re=   +0.19  (doubles in 3728 ms)
   t=2.55 speed=12.6595 bank=  38.484 |lambda|max=    50.8  max Re=   +0.18  (doubles in 3840 ms)
   t=2.60 speed=12.6763 bank=  37.131 |lambda|max=    50.8  max Re=   +0.17  (doubles in 3985 ms)
   t=2.65 speed=12.6595 bank=  36.162 |lambda|max=    50.8  max Re=   +0.17  (doubles in 4169 ms)
   t=2.70 speed=12.6088 bank=  35.555 |lambda|max=    50.6  max Re=   +0.16  (doubles in 4402 ms)
   t=2.75 speed=12.5243 bank=  35.300 |lambda|max=    39.9  max Re=  +39.91  (doubles in 17 ms)
   t=2.80 speed=12.4101 bank=  35.739 |lambda|max=    51.8  max Re=  +51.76  (doubles in 13 ms)
   t=2.85 speed=12.2599 bank=  39.858 |lambda|max=    35.5  max Re=   +0.21  (doubles in 3319 ms)
   t=2.90 speed=12.0776 bank=  47.254 |lambda|max=    36.0  max Re=   +0.23  (doubles in 3060 ms)
   t=2.95 speed=11.9007 bank=  55.054 |lambda|max=    35.4  max Re=   +0.34  (doubles in 2018 ms)
   t=3.00 speed=11.7450 bank=  62.271 |lambda|max=    32.4  max Re=   +0.49  (doubles in 1404 ms)
   worst |lambda| = 66.9 /s at t=0.2 -> RK4 limit 41.6 ms, margin of 1 ms: factor 41.6
   worst growth = 66.9 /s at t=0.2 -> doubling time 10.4 ```

### 6.3 The stall under five builds and five step sizes (E1)

```
sh run_stall_repro.sh /work/AI-glider > stall_repro.out
```
Builds the unmodified `sim/src/aircraft.c` with gcc -O3, gcc -O0, gcc -O3 -mfma -ffp-contract=fast, clang -O3,
clang -O3 -mfma.

Output (`stall_repro.out`):

```
== gcc_O3: gcc -std=c17 -O3
50cm     start bank 0 deg:  dt 2.000 ms: bank  -73.91 deg, height lost  31.03 m;  dt 1.000 ms: bank  +73.92 deg, height lost  31.04 m;  dt 0.500 ms: bank  +73.93 deg, height lost  31.07 m;  dt 0.250 ms: bank  -73.69 deg, height lost  30.74 m;  dt 0.125 ms: bank  +73.85 deg, height lost  30.95 m;
50cm     start bank 1e-06 deg:  dt 2.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 1.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.500 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.250 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.125 ms: bank  +74.49 deg, height lost  32.46 m;
50cm     start bank 0.1 deg:  dt 2.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 1.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.500 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.250 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.125 ms: bank  +74.34 deg, height lost  33.40 m;
50cm     start bank 2 deg:  dt 2.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 1.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.500 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.250 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.125 ms: bank  +74.24 deg, height lost  33.72 m;
EasyStar start bank 0 deg:  dt 2.000 ms: bank  +39.27 deg, height lost  11.48 m;  dt 1.000 ms: bank  +46.78 deg, height lost   9.67 m;  dt 0.500 ms: bank  -46.64 deg, height lost   9.69 m;  dt 0.250 ms: bank  -46.93 deg, height lost   9.66 m;  dt 0.125 ms: bank  -71.03 deg, height lost   8.66 m;
EasyStar start bank 1e-06 deg:  dt 2.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 1.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.500 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.250 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.125 ms: bank  +69.85 deg, height lost  11.66 m;
EasyStar start bank 0.1 deg:  dt 2.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 1.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.500 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.250 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.125 ms: bank  +68.43 deg, height lost  11.77 m;
EasyStar start bank 2 deg:  dt 2.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 1.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.500 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.250 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.125 ms: bank  +67.49 deg, height lost  11.76 m;
== gcc_O0: gcc -std=c17 -O0
50cm     start bank 0 deg:  dt 2.000 ms: bank  -73.91 deg, height lost  31.03 m;  dt 1.000 ms: bank  +73.92 deg, height lost  31.04 m;  dt 0.500 ms: bank  +73.93 deg, height lost  31.07 m;  dt 0.250 ms: bank  -73.69 deg, height lost  30.74 m;  dt 0.125 ms: bank  +73.85 deg, height lost  30.95 m;
50cm     start bank 1e-06 deg:  dt 2.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 1.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.500 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.250 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.125 ms: bank  +74.49 deg, height lost  32.46 m;
50cm     start bank 0.1 deg:  dt 2.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 1.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.500 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.250 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.125 ms: bank  +74.34 deg, height lost  33.40 m;
50cm     start bank 2 deg:  dt 2.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 1.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.500 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.250 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.125 ms: bank  +74.24 deg, height lost  33.72 m;
EasyStar start bank 0 deg:  dt 2.000 ms: bank  +39.27 deg, height lost  11.48 m;  dt 1.000 ms: bank  +46.78 deg, height lost   9.67 m;  dt 0.500 ms: bank  -46.64 deg, height lost   9.69 m;  dt 0.250 ms: bank  -46.93 deg, height lost   9.66 m;  dt 0.125 ms: bank  -71.03 deg, height lost   8.66 m;
EasyStar start bank 1e-06 deg:  dt 2.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 1.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.500 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.250 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.125 ms: bank  +69.85 deg, height lost  11.66 m;
EasyStar start bank 0.1 deg:  dt 2.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 1.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.500 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.250 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.125 ms: bank  +68.43 deg, height lost  11.77 m;
EasyStar start bank 2 deg:  dt 2.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 1.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.500 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.250 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.125 ms: bank  +67.49 deg, height lost  11.76 m;
== gcc_O3_fma: gcc -std=c17 -O3 -mfma -ffp-contract=fast
50cm     start bank 0 deg:  dt 2.000 ms: bank  +73.93 deg, height lost  31.06 m;  dt 1.000 ms: bank  +73.88 deg, height lost  30.99 m;  dt 0.500 ms: bank  -73.70 deg, height lost  30.75 m;  dt 0.250 ms: bank  -73.68 deg, height lost  30.73 m;  dt 0.125 ms: bank  +73.88 deg, height lost  30.99 m;
50cm     start bank 1e-06 deg:  dt 2.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 1.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.500 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.250 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.125 ms: bank  +74.49 deg, height lost  32.46 m;
50cm     start bank 0.1 deg:  dt 2.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 1.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.500 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.250 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.125 ms: bank  +74.34 deg, height lost  33.40 m;
50cm     start bank 2 deg:  dt 2.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 1.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.500 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.250 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.125 ms: bank  +74.24 deg, height lost  33.72 m;
EasyStar start bank 0 deg:  dt 2.000 ms: bank  +68.55 deg, height lost   8.80 m;  dt 1.000 ms: bank  +73.18 deg, height lost   8.51 m;  dt 0.500 ms: bank  +71.46 deg, height lost   8.63 m;  dt 0.250 ms: bank  -68.63 deg, height lost   8.79 m;  dt 0.125 ms: bank  +73.79 deg, height lost   8.47 m;
EasyStar start bank 1e-06 deg:  dt 2.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 1.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.500 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.250 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.125 ms: bank  +69.85 deg, height lost  11.66 m;
EasyStar start bank 0.1 deg:  dt 2.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 1.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.500 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.250 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.125 ms: bank  +68.43 deg, height lost  11.77 m;
EasyStar start bank 2 deg:  dt 2.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 1.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.500 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.250 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.125 ms: bank  +67.49 deg, height lost  11.76 m;
== clang_O3: clang -std=c17 -O3
50cm     start bank 0 deg:  dt 2.000 ms: bank  -73.91 deg, height lost  31.03 m;  dt 1.000 ms: bank  +73.92 deg, height lost  31.04 m;  dt 0.500 ms: bank  +73.93 deg, height lost  31.07 m;  dt 0.250 ms: bank  -73.69 deg, height lost  30.74 m;  dt 0.125 ms: bank  +73.85 deg, height lost  30.95 m;
50cm     start bank 1e-06 deg:  dt 2.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 1.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.500 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.250 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.125 ms: bank  +74.49 deg, height lost  32.46 m;
50cm     start bank 0.1 deg:  dt 2.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 1.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.500 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.250 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.125 ms: bank  +74.34 deg, height lost  33.40 m;
50cm     start bank 2 deg:  dt 2.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 1.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.500 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.250 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.125 ms: bank  +74.24 deg, height lost  33.72 m;
EasyStar start bank 0 deg:  dt 2.000 ms: bank  +39.27 deg, height lost  11.48 m;  dt 1.000 ms: bank  +46.78 deg, height lost   9.67 m;  dt 0.500 ms: bank  -46.64 deg, height lost   9.69 m;  dt 0.250 ms: bank  -46.93 deg, height lost   9.66 m;  dt 0.125 ms: bank  -71.03 deg, height lost   8.66 m;
EasyStar start bank 1e-06 deg:  dt 2.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 1.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.500 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.250 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.125 ms: bank  +69.85 deg, height lost  11.66 m;
EasyStar start bank 0.1 deg:  dt 2.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 1.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.500 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.250 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.125 ms: bank  +68.43 deg, height lost  11.77 m;
EasyStar start bank 2 deg:  dt 2.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 1.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.500 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.250 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.125 ms: bank  +67.49 deg, height lost  11.76 m;
== clang_O3_fma: clang -std=c17 -O3 -mfma
50cm     start bank 0 deg:  dt 2.000 ms: bank  -73.86 deg, height lost  30.96 m;  dt 1.000 ms: bank  +73.93 deg, height lost  31.07 m;  dt 0.500 ms: bank  +73.85 deg, height lost  30.95 m;  dt 0.250 ms: bank  +73.75 deg, height lost  30.81 m;  dt 0.125 ms: bank  +73.88 deg, height lost  31.00 m;
50cm     start bank 1e-06 deg:  dt 2.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 1.000 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.500 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.250 ms: bank  +74.49 deg, height lost  32.46 m;  dt 0.125 ms: bank  +74.49 deg, height lost  32.46 m;
50cm     start bank 0.1 deg:  dt 2.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 1.000 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.500 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.250 ms: bank  +74.34 deg, height lost  33.40 m;  dt 0.125 ms: bank  +74.34 deg, height lost  33.40 m;
50cm     start bank 2 deg:  dt 2.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 1.000 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.500 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.250 ms: bank  +74.24 deg, height lost  33.72 m;  dt 0.125 ms: bank  +74.24 deg, height lost  33.72 m;
EasyStar start bank 0 deg:  dt 2.000 ms: bank  -39.31 deg, height lost  11.46 m;  dt 1.000 ms: bank  -71.68 deg, height lost   8.62 m;  dt 0.500 ms: bank  +71.44 deg, height lost   8.64 m;  dt 0.250 ms: bank  -46.56 deg, height lost   9.70 m;  dt 0.125 ms: bank  -71.25 deg, height lost   8.65 m;
EasyStar start bank 1e-06 deg:  dt 2.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 1.000 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.500 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.250 ms: bank  +69.85 deg, height lost  11.66 m;  dt 0.125 ms: bank  +69.85 deg, height lost  11.66 m;
EasyStar start bank 0.1 deg:  dt 2.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 1.000 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.500 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.250 ms: bank  +68.43 deg, height lost  11.77 m;  dt 0.125 ms: bank  +68.43 deg, height lost  11.77 m;
EasyStar start bank 2 deg:  dt 2.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 1.000 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.500 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.250 ms: bank  +67.49 deg, height lost  11.76 m;  dt 0.125 ms: bank  +67.49 deg, height lost  11.76 m;
```

### 6.4 The hands-off throw with a small bank and in gusts (E1)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/throw_flight.cpp \
    $WORK/build/simulator/libglider_flight.a $WORK/build/sim/libglider_sim.a $WORK/build/supervisor/libsupervisor_logic.a \
    $WORK/build/flight/libflight_software.a -lm -o $WORK/E/throw_flight && $WORK/E/throw_flight
gcc -std=c17 -O2 -Isim/include $WORK/E/throw_tilt.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/throw_tilt && $WORK/E/throw_tilt
```
`throw_flight` is the throw of `flight_test` through the prebuilt simulator library; the bank is set on the
glider in the hand before `launch()`. The wind rows change nothing but the seed and `set_wind`.
`throw_tilt` is the flight model alone from the moment of release.

Output (`throw_flight.out`):

```
50 cm, calm air, bank at release:
   bank deg   result    sink m/s   distance m   largest bank deg   bank at ground deg
     0.00    landed      1.62      18.15           0.0                0.0
     0.01    CRASHED     2.45      15.65          22.8               10.3
     0.10    CRASHED     2.48      15.56          23.5               10.6
     1.00    CRASHED     2.51      15.43          24.6               11.1
     2.00    CRASHED     2.54      15.34          25.3               11.5
     5.00    CRASHED     2.55      15.26          26.0               12.0
50 cm, thrown level into 2 m/s of wind with the simulator's gusts, seeds 1..40: crashed 27 of 40; sink mean 2.76, largest 4.80 m/s; distance 8.3 .. 16.0 m; largest bank 43.7 deg
50 cm, thrown level into 4 m/s of wind with the simulator's gusts, seeds 1..40: crashed 32 of 40; sink mean 3.34, largest 6.01 m/s; distance 3.3 .. 13.7 m; largest bank 58.1 deg
EasyStar 3, calm air, bank at release:
   bank deg   result    sink m/s   distance m   largest bank deg   bank at ground deg
     0.00    landed      1.62      17.80           0.0                0.0
     0.01    landed      1.62      17.80           0.0                0.0
     0.10    landed      1.62      17.80           0.1                0.1
     1.00    landed      1.62      17.78           1.0                0.8
     2.00    landed      1.62      17.74           2.0                1.6
     5.00    landed      1.65      17.47           5.0                4.0
EasyStar 3, thrown level into 2 m/s of wind with the simulator's gusts, seeds 1..40: crashed 3 of 40; sink mean 1.77, largest 3.23 m/s; distance 10.3 .. 20.0 m; largest bank 21.1 deg
EasyStar 3, thrown level into 4 m/s of wind with the simulator's gusts, seeds 1..40: crashed 20 of 40; sink mean 2.53, largest 4.08 m/s; distance 4.3 .. 22.3 m; largest bank 45.8 deg
```


Output (`throw_tilt.out`):

```
50cm: hands-off throw, released 1.8 m up at 3 deg nose up
  speed m/s  bank at release deg   largest bank deg   bank at ground deg   distance m   sink at ground m/s   time s
    7.50          0.0                   0.00               0.00            16.94         1.63             3.09
    7.50          0.1                  23.46              10.63            14.41         2.48             2.64
    7.50          1.0                  24.56              11.16            14.28         2.52             2.62
    7.50          2.0                  25.26              11.53            14.19         2.54             2.61
    7.50          5.0                  25.99              12.01            14.14         2.55             2.61
    6.75          0.0                   0.00              -0.00            15.15         1.53             2.79
    6.75          0.1                   0.10               0.03            15.15         1.53             2.79
    6.75          1.0                   1.00               0.30            15.15         1.53             2.79
    6.75          2.0                   2.00               0.60            15.15         1.53             2.79
    6.75          5.0                   5.00               1.50            15.10         1.52             2.78
    6.00          0.0                   0.00              -0.00            12.56         1.43             2.34
    6.00          0.1                   0.10               0.03            12.56         1.43             2.34
    6.00          1.0                   1.00               0.33            12.56         1.43             2.34
    6.00          2.0                   2.00               0.65            12.56         1.43             2.34
    6.00          5.0                   5.00               1.64            12.50         1.43             2.33
EasyStar: hands-off throw, released 1.8 m up at 3 deg nose up
  speed m/s  bank at release deg   largest bank deg   bank at ground deg   distance m   sink at ground m/s   time s
    7.50          0.0                   0.00              -0.00            16.66         1.62             2.34
    7.50          0.1                   0.10               0.08            16.66         1.62             2.34
    7.50          1.0                   1.00               0.79            16.65         1.62             2.34
    7.50          2.0                   2.00               1.59            16.61         1.62             2.33
    7.50          5.0                   5.00               3.95            16.34         1.64             2.29
    6.75          0.0                   0.00              -0.00            12.61         1.86             1.88
    6.75          0.1                   0.10               0.08            12.61         1.86             1.88
    6.75          1.0                   1.00               0.78            12.60         1.86             1.88
    6.75          2.0                   2.00               1.56            12.59         1.87             1.88
    6.75          5.0                   5.00               3.89            12.43         1.89             1.85
    6.00          0.0                   0.00               0.00             6.29         3.50             1.03
    6.00          0.1                  26.14              21.80             6.22         3.85             1.03
    6.00          1.0                  29.98              24.65             6.18         3.93             1.03
    6.00          2.0                  30.92              25.35             6.15         3.95             1.02
    6.00          5.0                  32.66              26.67             6.10         3.99             1.02
```

### 6.5 Order of work in one millisecond (E2)

```
python3 make_flight_x.py /work/AI-glider && sh run_x.sh /work/AI-glider $WORK && ./sched > sched.out
```

Output (`sched.out`):

```
Autopilot path (50 cm glider, seed 1, wind 2 m/s, autopilot engaged): one line per millisecond, printed after the sensors ran
     26884  rate_q  +0.00490  imu+control      autopilot elevator -> pulse 1522.49  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0698 deg
     26885  rate_q  +0.00513  imu+control run  autopilot elevator -> pulse 1522.42  frame       supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0693 deg
     26886  rate_q  +0.00591  imu+control      autopilot elevator -> pulse 1522.42  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0688 deg
     26887  rate_q  +0.00634  imu+control      autopilot elevator -> pulse 1522.42  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0683 deg
     26888  rate_q  +0.00716  imu+control      autopilot elevator -> pulse 1522.42  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0679 deg
     26889  rate_q  +0.00794  imu+control      autopilot elevator -> pulse 1522.42  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0674 deg
     26890  rate_q  +0.00868  imu+control run  autopilot elevator -> pulse 1522.45  frame sent  supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0670 deg
     26891  rate_q  +0.00935  imu+control      autopilot elevator -> pulse 1522.45  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0666 deg
     26892  rate_q  +0.00990  imu+control      autopilot elevator -> pulse 1522.45  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0662 deg
     26893  rate_q  +0.01037  imu+control      autopilot elevator -> pulse 1522.45  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0658 deg
     26894  rate_q  +0.01070  imu+control      autopilot elevator -> pulse 1522.45  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0654 deg
     26895  rate_q  +0.01114  imu+control run  autopilot elevator -> pulse 1522.59  frame       supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0650 deg
     26896  rate_q  +0.01189  imu+control      autopilot elevator -> pulse 1522.59  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0646 deg
     26897  rate_q  +0.01261  imu+control      autopilot elevator -> pulse 1522.59  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0642 deg
     26898  rate_q  +0.01318  imu+control      autopilot elevator -> pulse 1522.59  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0639 deg
     26899  rate_q  +0.01320  imu+control      autopilot elevator -> pulse 1522.59  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0635 deg
     26900  rate_q  +0.01375  imu+control run  autopilot elevator -> pulse 1522.43  frame sent  supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0632 deg
     26901  rate_q  +0.01449  imu+control      autopilot elevator -> pulse 1522.43  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0629 deg
     26902  rate_q  +0.01515  imu+control      autopilot elevator -> pulse 1522.43  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0625 deg
     26903  rate_q  +0.01512  imu+control      autopilot elevator -> pulse 1522.43  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0622 deg
     26904  rate_q  +0.01493  imu+control      autopilot elevator -> pulse 1522.43  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0619 deg
     26905  rate_q  +0.01518  imu+control run  autopilot elevator -> pulse 1522.61  frame       supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0616 deg
     26906  rate_q  +0.01506  imu+control      autopilot elevator -> pulse 1522.61  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0613 deg
     26907  rate_q  +0.01445  imu+control      autopilot elevator -> pulse 1522.61  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0611 deg
     26908  rate_q  +0.01411  imu+control      autopilot elevator -> pulse 1522.61  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0608 deg
     26909  rate_q  +0.01355  imu+control      autopilot elevator -> pulse 1522.61  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0605 deg
     26910  rate_q  +0.01300  imu+control run  autopilot elevator -> pulse 1522.36  frame sent  supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0602 deg
     26911  rate_q  +0.01274  imu+control      autopilot elevator -> pulse 1522.36  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0600 deg
     26912  rate_q  +0.01215  imu+control      autopilot elevator -> pulse 1522.36  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0597 deg
     26913  rate_q  +0.01150  imu+control      autopilot elevator -> pulse 1522.36  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0595 deg
     26914  rate_q  +0.01058  imu+control      autopilot elevator -> pulse 1522.36  frame       supervisor      servo pulse 1521  wanted  -1.0500 deg  surface  -1.0593 deg
     26915  rate_q  +0.00958  imu+control run  autopilot elevator -> pulse 1522.48  frame       supervisor run  servo pulse 1521  wanted  -1.0500 deg  surface  -1.0590 deg

6000 frames in 60 s (100 per second). Elevator value in the frame equals the control result of: the same millisecond only 0, 5 ms earlier only 1456, both (unchanged) 4544, neither 0

Pilot path (glider in the hand): the pitch stick jumps to +0.5 between ms 1003 and 1004
      1003  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1004  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1005  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor run  servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1006  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1007  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1008  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1009  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1010  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame sent  supervisor run  servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1011  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1012  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1013  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1014  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1015  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor run  servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1016  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1017  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1018  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1019  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1500  wanted  -0.0000 deg  surface  +0.0000 deg
      1020  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame sent  supervisor run  servo pulse 1755  wanted -12.7500 deg  surface  -0.3188 deg
      1021  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -0.6295 deg
      1022  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -0.9325 deg
      1023  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -1.2280 deg
      1024  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -1.5160 deg
      1025  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor run  servo pulse 1755  wanted -12.7500 deg  surface  -1.7969 deg
      1026  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -2.0707 deg
      1027  rate_q  +0.00000  imu+control      autopilot elevator -> pulse 1501.56  frame       supervisor      servo pulse 1755  wanted -12.7500 deg  surface  -2.3377 deg
```

### 6.6 Delay tolerance of the autopilot loops (E2)

```
./delay 4 > delay_wind4.out;  ./delay 2 > delay_wind2.out          # pure extra delay on the autopilot's frames
(./delay 4 board; ./delay 2 board) > delay_board.out               # pulse latch 20 ms, pulse 2 ms, frames 3, 13, 23 ms late
for d in 0 10 20 40 50 60 80 120 200 300; do X_LINK=$d ./seeds_x holds 1 5 > x_link_$d.tsv; done   # summarised in x_link.out
X_PWM=20 X_DELAY=2 X_LINK=3 ./seeds_x holds 1 5 > x_real.tsv       # 0 of 600 checks failed
for e in 23 33 43 53; do X_PWM=20 X_DELAY=2 X_LINK=$e ./seeds_x holds 1 5 > x_board_$e.tsv; done   # x_board.out
./seeds_x holds 1 5 > x_baseline.tsv; cmp x_baseline.tsv seeds_holds_1_5.tsv                        # identical
```

Output (`delay_wind4.out`):

```
wind 4 m/s, seeds 1..5, 60 s of level flight on the autopilot; extra delay on the autopilot's frames
airframe  delay_ms  bank_rms_deg  bank_max_deg  rollrate_rms_deg_s  rudder_rms_deg  roll-rate zero crossings per s (x0.5 = Hz)  flights lost
50cm           0        2.09          9.7            27.7           2.11           5.91                                  0 of 5
50cm           5        2.19         10.1            29.0           2.22           5.89                                  0 of 5
50cm          10        2.29         10.6            30.3           2.34           5.71                                  0 of 5
50cm          15        2.40         10.9            31.7           2.45           5.46                                  0 of 5
50cm          20        2.53         11.2            33.1           2.58           5.42                                  0 of 5
50cm          30        2.82         11.0            36.6           2.89           5.13                                  0 of 5
50cm          40        3.19         11.2            40.7           3.27           4.89                                  0 of 5
50cm          50        3.77         13.7            47.1           3.92           4.66                                  0 of 5
50cm          60        9.71         78.3            82.3           6.26           4.43                                  4 of 5
50cm          80       15.71         96.2           108.4           7.52           4.27                                  4 of 5
50cm         100       20.38        112.5           121.3           7.85           4.23                                  4 of 5
50cm         120       15.36        106.1            99.3           6.94           4.13                                  4 of 5
50cm         160       11.12         98.7            71.4           5.29           4.48                                  2 of 5
50cm         200        2.69         11.0            25.2           2.13           5.33                                  0 of 5
50cm         300        2.18          8.8            19.0           1.59           6.57                                  0 of 5
EasyStar       0        0.76          3.1             3.5           0.44           4.75                                  0 of 5
EasyStar       5        0.76          3.1             3.5           0.44           4.81                                  0 of 5
EasyStar      10        0.76          3.1             3.5           0.44           4.84                                  0 of 5
EasyStar      15        0.77          3.1             3.6           0.44           4.73                                  0 of 5
EasyStar      20        0.77          3.1             3.6           0.45           4.74                                  0 of 5
EasyStar      30        0.77          3.2             3.7           0.45           4.71                                  0 of 5
EasyStar      40        0.77          3.2             3.8           0.46           4.78                                  0 of 5
EasyStar      50        0.78          3.2             3.9           0.46           4.70                                  0 of 5
EasyStar      60        0.78          3.3             4.1           0.47           4.73                                  0 of 5
EasyStar      80        0.80          3.3             4.3           0.48           4.43                                  0 of 5
EasyStar     100        0.82          3.4             4.6           0.49           4.36                                  0 of 5
EasyStar     120        0.85          3.5             4.9           0.51           4.08                                  0 of 5
EasyStar     160        0.92          3.6             5.6           0.54           3.73                                  0 of 5
EasyStar     200        1.03          3.9             6.4           0.58           3.40                                  0 of 5
EasyStar     300        1.53          5.6             9.3           0.69           2.53                                  0 of 5

real	1m16.750s
user	0m41.357s
sys	0m0.016s
```


Output (`delay_wind2.out`):

```
wind 2 m/s, seeds 1..5, 60 s of level flight on the autopilot; extra delay on the autopilot's frames
airframe  delay_ms  bank_rms_deg  bank_max_deg  rollrate_rms_deg_s  rudder_rms_deg  roll-rate zero crossings per s (x0.5 = Hz)  flights lost
50cm           0        1.08          4.6            14.0           1.18           5.76                                  0 of 5
50cm           5        1.14          4.8            14.7           1.25           5.70                                  0 of 5
50cm          10        1.20          5.0            15.4           1.32           5.42                                  0 of 5
50cm          15        1.27          5.2            16.3           1.40           5.26                                  0 of 5
50cm          20        1.35          5.3            17.2           1.49           5.22                                  0 of 5
50cm          30        1.54          5.6            19.5           1.70           4.96                                  0 of 5
50cm          40        1.82          6.4            22.8           2.02           4.66                                  0 of 5
50cm          50        2.27          7.9            28.0           2.50           4.44                                  0 of 5
50cm          60        2.88          9.5            35.0           3.16           4.14                                  0 of 5
50cm          80        7.46         57.2            72.5           6.08           3.82                                  0 of 5
50cm         100       13.56         86.7           105.1           7.94           3.80                                  4 of 5
50cm         120       13.40         99.8            88.4           6.53           3.69                                  4 of 5
50cm         160        2.78         15.4            27.0           2.59           3.69                                  0 of 5
50cm         200        1.57          5.9            14.3           1.32           4.58                                  0 of 5
50cm         300        1.13          4.3             9.7           0.86           6.18                                  0 of 5
EasyStar       0        0.42          1.6             1.8           0.23           4.66                                  0 of 5
EasyStar       5        0.43          1.6             1.8           0.23           4.68                                  0 of 5
EasyStar      10        0.43          1.6             1.8           0.23           4.65                                  0 of 5
EasyStar      15        0.43          1.6             1.8           0.23           4.61                                  0 of 5
EasyStar      20        0.43          1.6             1.8           0.23           4.63                                  0 of 5
EasyStar      30        0.43          1.7             1.9           0.23           4.67                                  0 of 5
EasyStar      40        0.44          1.7             1.9           0.24           4.63                                  0 of 5
EasyStar      50        0.44          1.7             2.0           0.24           4.61                                  0 of 5
EasyStar      60        0.44          1.7             2.0           0.24           4.47                                  0 of 5
EasyStar      80        0.45          1.8             2.2           0.25           4.32                                  0 of 5
EasyStar     100        0.47          1.8             2.3           0.26           4.15                                  0 of 5
EasyStar     120        0.48          1.9             2.4           0.26           4.03                                  0 of 5
EasyStar     160        0.52          2.0             2.8           0.28           3.54                                  0 of 5
EasyStar     200        0.58          2.1             3.1           0.30           3.35                                  0 of 5
EasyStar     300        0.85          2.9             4.7           0.36           2.61                                  0 of 5
```


Output (`delay_board.out`):

```
real-board timing: pulses latched every 20 ms + 2 ms pulse; the delay column is wire + supervisor phase (3) plus 0, 10 or 20 ms for a servo's dead time
wind 4 m/s, seeds 1..5, 60 s of level flight on the autopilot; extra delay on the autopilot's frames
airframe  delay_ms  bank_rms_deg  bank_max_deg  rollrate_rms_deg_s  rudder_rms_deg  roll-rate zero crossings per s (x0.5 = Hz)  flights lost
50cm           3        2.45         11.0            32.1           2.49           5.43                                  0 of 5
50cm          13        2.72         11.1            35.3           2.77           5.13                                  0 of 5
50cm          23        3.05         10.9            39.2           3.12           4.94                                  0 of 5
EasyStar       3        0.77          3.1             3.6           0.44           4.73                                  0 of 5
EasyStar      13        0.77          3.1             3.7           0.45           4.79                                  0 of 5
EasyStar      23        0.77          3.2             3.8           0.45           4.75                                  0 of 5
real-board timing: pulses latched every 20 ms + 2 ms pulse; the delay column is wire + supervisor phase (3) plus 0, 10 or 20 ms for a servo's dead time
wind 2 m/s, seeds 1..5, 60 s of level flight on the autopilot; extra delay on the autopilot's frames
airframe  delay_ms  bank_rms_deg  bank_max_deg  rollrate_rms_deg_s  rudder_rms_deg  roll-rate zero crossings per s (x0.5 = Hz)  flights lost
50cm           3        1.29          5.2            16.6           1.42           5.26                                  0 of 5
50cm          13        1.47          5.4            18.7           1.62           5.01                                  0 of 5
50cm          23        1.71          6.2            21.5           1.89           4.70                                  0 of 5
EasyStar       3        0.43          1.6             1.8           0.23           4.62                                  0 of 5
EasyStar      13        0.43          1.7             1.9           0.23           4.63                                  0 of 5
EasyStar      23        0.43          1.7             1.9           0.24           4.62                                  0 of 5
```


Output (`x_link.out`):

```
autopilot frames delayed by 0 ms:
30 flights, 600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 10 ms:
30 flights, 600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 20 ms:
30 flights, 600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 40 ms:
30 flights, 600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 60 ms:
30 flights, 600 checks, 10 failed checks in 5 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                2 of   100 checks failed, in   1 of 5 flights
   holds_50cm_wind4                8 of   100 checks failed, in   4 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 80 ms:
30 flights, 600 checks, 32 failed checks in 9 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2               16 of   100 checks failed, in   4 of 5 flights
   holds_50cm_wind4               16 of   100 checks failed, in   5 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 120 ms:
30 flights, 600 checks, 27 failed checks in 8 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2               13 of   100 checks failed, in   4 of 5 flights
   holds_50cm_wind4               14 of   100 checks failed, in   4 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 50 ms:
30 flights, 600 checks, 4 failed checks in 3 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                4 of   100 checks failed, in   3 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 200 ms:
30 flights, 600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
autopilot frames delayed by 300 ms:
30 flights, 600 checks, 1 failed checks in 1 flights
   holds_50cm_wind0                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind2                0 of   100 checks failed, in   0 of 5 flights
   holds_50cm_wind4                1 of   100 checks failed, in   1 of 5 flights
   holds_EasyStar_wind0            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind2            0 of   100 checks failed, in   0 of 5 flights
   holds_EasyStar_wind4            0 of   100 checks failed, in   0 of 5 flights
```


Output (`x_board.out`):

```
board timing (pulse latch 20 ms + 2 ms pulse) and frames 23 ms late (3 known + 20 for the unmeasured delays):
30 flights, 600 checks, 0 failed checks in 0 flights
board timing (pulse latch 20 ms + 2 ms pulse) and frames 33 ms late (3 known + 30 for the unmeasured delays):
30 flights, 600 checks, 1 failed checks in 1 flights
   holds_50cm_wind4                1 of   100 checks failed, in   1 of 5 flights
board timing (pulse latch 20 ms + 2 ms pulse) and frames 43 ms late (3 known + 40 for the unmeasured delays):
30 flights, 600 checks, 9 failed checks in 4 flights
   holds_50cm_wind2                2 of   100 checks failed, in   1 of 5 flights
   holds_50cm_wind4                7 of   100 checks failed, in   3 of 5 flights
board timing (pulse latch 20 ms + 2 ms pulse) and frames 53 ms late (3 known + 50 for the unmeasured delays):
30 flights, 600 checks, 14 failed checks in 5 flights
   holds_50cm_wind2                2 of   100 checks failed, in   1 of 5 flights
   holds_50cm_wind4               12 of   100 checks failed, in   4 of 5 flights
```

### 6.7 Reproducibility across compilers and libraries (E3)

```
g++     -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/sens.cpp simulator/src/sensors.cpp -lm -o $WORK/E/sens_gcc
clang++ -std=c++20 -O2 (same) -o $WORK/E/sens_clang;   clang++ -stdlib=libc++ (same) -o $WORK/E/sens_libcxx
for b in gcc clang libcxx; do ./sens_$b first; done > sens_first.out
sh run_repro.sh /work/AI-glider > repro.out                     # original sources, seven builds
sh run_repro.sh /work/AI-glider $WORK/E/fixed > repro_fixed.out  # with the remedy
git -C /work/AI-glider show 10f782d --stat                      # the repository's own record
```
`sens.cpp` links the repository's unmodified `sensors.cpp` against empty estimator functions.

Output (`sens_first.out`):

```
== g++ (libstdc++), seed 2
imu 0  gyro -0.009585030 +0.007734975 -0.004116706  accel +0.098391533 -0.152357131 -9.881326675
imu 1  gyro -0.006513462 +0.005351291 +0.004751471  accel +0.050387084 -0.107452251 -9.929578781
gnss 0 north +0.384953 east -0.441249 height -0.091156  velocity +0.086065 +0.099074 -0.052213
baro 0 101326.1719  pitot 0 +0.490612  compass 0 +0.410033 -0.009502 +0.961465
== clang++ (same libstdc++), seed 2
imu 0  gyro -0.004116706 +0.007734975 -0.009585030  accel -0.071327053 -0.152357131 -9.711608887
imu 1  gyro +0.004751471 +0.005351291 -0.006513462  accel -0.119578436 -0.107452251 -9.759613037
gnss 0 north +0.098713 east -0.441249 height -0.492101  velocity -0.027847 +0.099074 +0.161372
baro 0 101326.1719  pitot 0 +0.490612  compass 0 +0.431320 -0.009502 +0.940179
== clang++ -stdlib=libc++, seed 2
imu 0  gyro +0.007734975 -0.004116706 -0.005782893  accel -0.000820140 +0.098391533 -9.962357521
imu 1  gyro +0.005351291 +0.004751471 -0.005302528  accel -0.185841903 +0.050387084 -9.917451859
gnss 0 north -0.387729 east +0.204595 height +0.124034  velocity +0.114419 +0.086065 +0.185763
baro 0 101323.9531  pitot 0 +0.375392  compass 0 +0.363814 +0.058004 +0.933274
```


Output (`repro.out`):

```
reference gcc_O3
   ('A', 0.0, [0.0, 0.0, -1.8], 0.0, 0.0, [-2.819242, 0.0, 0.0])
   ('A', 15.22, [43.644845246, 2.38060471, -30.030299809], 3.390077, 7.429038, [-5.020416, 0.812309, -0.393983])
   ('A', 25.22, [71.60878753, 10.068186909, -30.584841513], -1.780802, 6.674088, [-3.176167, 1.478695, -0.502754])
   ('A', 35.22, [100.005715715, 21.670981371, -30.54359755], -4.36383, 6.736666, [-4.460169, 0.087488, 0.038339])
   ('A', 45.22, [122.569265556, 27.149990351, -30.28589459], 0.560522, 6.933428, [-5.710276, 0.221734, 0.042039])
   ('A', 55.22, [144.666755861, 30.955707931, -30.960180335], -2.75971, 6.730145, [-5.19089, -0.536738, -0.092887])
   ('A', 65.22, [166.096617831, 34.438572312, -30.290590865], -3.727249, 7.133471, [-5.362407, 1.785624, -0.226418])
   ('A', 75.22, [183.189401127, 40.097213758, -30.411985248], 4.600235, 6.782594, [-5.285914, -0.430144, -0.414239])
   ('B', 1.0, [5.737662572, 0.0, -2.32669156], 0.0, 5.69714, [0.0, 0.0, 0.0])
   ('B', 2.0, [10.574888704, 0.0, -2.284487923], 0.0, 4.628354, [0.0, 0.0, 0.0])
   ('B', 3.0, [15.673208576, 0.0, -0.744857742], 0.0, 6.128228, [0.0, 0.0, 0.0])
   ('B', 3.4, [18.147630349, 0.0, -0.039117204], 0.0, 0.0, [0.0, 0.0, 0.0])
   ('B', 3.4, [18.147630349, 0.0, -0.039117204], 0.0, 0.0, [0.0, 0.0, 0.0])
   ('B', 'touchdown', 18.147630349, 1.622483835)
   ('C', 0.0, [0.0, 0.0, -1.8], 0.0, 0.0, [-2.819242, 0.0, 0.0])
   ('C', 8.78, [62.790516742, 3.169420049, -30.010847291], -0.093233, 11.504617, [-5.039493, -0.126075, -0.660696])
   ('C', 18.78, [102.284683464, 5.442712541, -29.607827255], -0.26855, 9.203818, [-3.599617, 0.852708, 0.148053])
   ('C', 28.78, [155.619556624, 12.703648521, -30.746437501], 0.093346, 9.60478, [-5.201217, 0.082553, 0.032847])
   ('C', 38.78, [201.364203309, 24.427981719, -31.036904898], 0.06326, 7.888962, [-3.89448, 0.381869, -0.176587])
   ('C', 48.78, [237.806628757, 39.460689124, -31.040035749], 1.517355, 8.745329, [-5.42232, 1.020252, -0.364917])
   ('C', 58.78, [283.115254244, 61.344116247, -31.081295892], 1.379288, 8.376474, [-4.559856, 0.181001, -0.009681])
   ('C', 68.78, [320.431978494, 89.323205813, -30.993406711], 0.173034, 9.10445, [-5.944978, 0.334068, -0.462145])
gcc_O0: difference from gcc_O3
   output identical in every printed digit
gcc_O3_fma: difference from gcc_O3
   A t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   A t= 15.22  position differs  0.000e+00 m   bank   +3.390 ->   +3.390 deg   airspeed 7.429 -> 7.429   wind differs 0.000e+00 m/s
   A t= 25.22  position differs  8.550e-05 m   bank   -1.781 ->   -1.781 deg   airspeed 6.674 -> 6.674   wind differs 1.000e-06 m/s
   A t= 35.22  position differs  2.881e-03 m   bank   -4.364 ->   -4.366 deg   airspeed 6.737 -> 6.737   wind differs 1.000e-06 m/s
   A t= 45.22  position differs  1.848e-02 m   bank   +0.561 ->   +0.561 deg   airspeed 6.933 -> 6.933   wind differs 2.000e-06 m/s
   A t= 55.22  position differs  4.166e-02 m   bank   -2.760 ->   -2.758 deg   airspeed 6.730 -> 6.730   wind differs 3.000e-06 m/s
   A t= 65.22  position differs  6.381e-02 m   bank   -3.727 ->   -3.719 deg   airspeed 7.133 -> 7.133   wind differs 3.000e-06 m/s
   A t= 75.22  position differs  8.502e-02 m   bank   +4.600 ->   +4.601 deg   airspeed 6.783 -> 6.783   wind differs 3.000e-06 m/s
   B t=  1.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 5.697 -> 5.697   wind differs 0.000e+00 m/s
   B t=  2.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 4.628 -> 4.628   wind differs 0.000e+00 m/s
   B t=  3.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 6.128 -> 6.128   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   C t=  8.78  position differs  0.000e+00 m   bank   -0.093 ->   -0.093 deg   airspeed 11.505 -> 11.505   wind differs 0.000e+00 m/s
   C t= 18.78  position differs  7.688e-04 m   bank   -0.269 ->   -0.269 deg   airspeed 9.204 -> 9.204   wind differs 0.000e+00 m/s
   C t= 28.78  position differs  1.569e-03 m   bank   +0.093 ->   +0.092 deg   airspeed 9.605 -> 9.605   wind differs 0.000e+00 m/s
   C t= 38.78  position differs  3.871e-03 m   bank   +0.063 ->   +0.064 deg   airspeed 7.889 -> 7.889   wind differs 2.000e-06 m/s
   C t= 48.78  position differs  1.066e-02 m   bank   +1.517 ->   +1.514 deg   airspeed 8.745 -> 8.746   wind differs 6.000e-06 m/s
   C t= 58.78  position differs  2.659e-02 m   bank   +1.379 ->   +1.379 deg   airspeed 8.376 -> 8.376   wind differs 2.000e-06 m/s
   C t= 68.78  position differs  4.747e-02 m   bank   +0.173 ->   +0.172 deg   airspeed 9.104 -> 9.104   wind differs 1.000e-06 m/s
gcc_O3_ulp: difference from gcc_O3
   A t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   A t= 15.22  position differs  0.000e+00 m   bank   +3.390 ->   +3.390 deg   airspeed 7.429 -> 7.429   wind differs 0.000e+00 m/s
   A t= 25.22  position differs  0.000e+00 m   bank   -1.781 ->   -1.781 deg   airspeed 6.674 -> 6.674   wind differs 0.000e+00 m/s
   A t= 35.22  position differs  0.000e+00 m   bank   -4.364 ->   -4.364 deg   airspeed 6.737 -> 6.737   wind differs 0.000e+00 m/s
   A t= 45.22  position differs  6.893e-05 m   bank   +0.561 ->   +0.561 deg   airspeed 6.933 -> 6.933   wind differs 0.000e+00 m/s
   A t= 55.22  position differs  7.367e-04 m   bank   -2.760 ->   -2.758 deg   airspeed 6.730 -> 6.730   wind differs 1.000e-06 m/s
   A t= 65.22  position differs  1.970e-03 m   bank   -3.727 ->   -3.722 deg   airspeed 7.133 -> 7.133   wind differs 3.000e-06 m/s
   A t= 75.22  position differs  4.157e-03 m   bank   +4.600 ->   +4.599 deg   airspeed 6.783 -> 6.783   wind differs 0.000e+00 m/s
   B t=  1.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 5.697 -> 5.697   wind differs 0.000e+00 m/s
   B t=  2.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 4.628 -> 4.628   wind differs 0.000e+00 m/s
   B t=  3.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 6.128 -> 6.128   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   C t=  8.78  position differs  0.000e+00 m   bank   -0.093 ->   -0.093 deg   airspeed 11.505 -> 11.505   wind differs 0.000e+00 m/s
   C t= 18.78  position differs  7.688e-04 m   bank   -0.269 ->   -0.269 deg   airspeed 9.204 -> 9.204   wind differs 0.000e+00 m/s
   C t= 28.78  position differs  7.644e-04 m   bank   +0.093 ->   +0.093 deg   airspeed 9.605 -> 9.605   wind differs 0.000e+00 m/s
   C t= 38.78  position differs  2.754e-03 m   bank   +0.063 ->   +0.065 deg   airspeed 7.889 -> 7.889   wind differs 1.000e-06 m/s
   C t= 48.78  position differs  2.951e-03 m   bank   +1.517 ->   +1.516 deg   airspeed 8.745 -> 8.745   wind differs 1.000e-06 m/s
   C t= 58.78  position differs  7.683e-03 m   bank   +1.379 ->   +1.378 deg   airspeed 8.376 -> 8.377   wind differs 2.000e-06 m/s
   C t= 68.78  position differs  1.262e-02 m   bank   +0.173 ->   +0.174 deg   airspeed 9.104 -> 9.104   wind differs 3.000e-06 m/s
clang_O3: difference from gcc_O3
   A t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   A t= 15.22  position differs  0.000e+00 m   bank   +3.390 ->   +3.390 deg   airspeed 7.429 -> 7.429   wind differs 0.000e+00 m/s
   A t= 25.22  position differs  4.284e+00 m   bank   -1.781 ->   -2.224 deg   airspeed 6.674 -> 6.613   wind differs 7.140e-04 m/s
   A t= 35.22  position differs  1.581e+01 m   bank   -4.364 ->   -4.694 deg   airspeed 6.737 -> 6.659   wind differs 1.777e-03 m/s
   A t= 45.22  position differs  3.220e+01 m   bank   +0.561 ->   +0.256 deg   airspeed 6.933 -> 7.115   wind differs 2.765e-03 m/s
   A t= 55.22  position differs  5.148e+01 m   bank   -2.760 ->   -1.886 deg   airspeed 6.730 -> 6.711   wind differs 2.608e-03 m/s
   A t= 65.22  position differs  6.936e+01 m   bank   -3.727 ->   -3.188 deg   airspeed 7.133 -> 7.038   wind differs 9.210e-04 m/s
   A t= 75.22  position differs  8.353e+01 m   bank   +4.600 ->   +5.592 deg   airspeed 6.783 -> 6.892   wind differs 2.105e-03 m/s
   B t=  1.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 5.697 -> 5.697   wind differs 0.000e+00 m/s
   B t=  2.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 4.628 -> 4.628   wind differs 0.000e+00 m/s
   B t=  3.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 6.128 -> 6.128   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   C t=  8.78  position differs  0.000e+00 m   bank   -0.093 ->   -0.093 deg   airspeed 11.505 -> 11.505   wind differs 0.000e+00 m/s
   C t= 18.78  position differs  2.958e+00 m   bank   -0.269 ->   -0.468 deg   airspeed 9.204 -> 9.177   wind differs 1.134e-03 m/s
   C t= 28.78  position differs  1.085e+01 m   bank   +0.093 ->   -0.175 deg   airspeed 9.605 -> 9.676   wind differs 1.950e-03 m/s
   C t= 38.78  position differs  2.169e+01 m   bank   +0.063 ->   +0.070 deg   airspeed 7.889 -> 7.879   wind differs 5.420e-04 m/s
   C t= 48.78  position differs  3.366e+01 m   bank   +1.517 ->   +1.410 deg   airspeed 8.745 -> 8.800   wind differs 1.700e-05 m/s
   C t= 58.78  position differs  4.712e+01 m   bank   +1.379 ->   +1.469 deg   airspeed 8.376 -> 8.461   wind differs 1.965e-03 m/s
   C t= 68.78  position differs  5.767e+01 m   bank   +0.173 ->   +0.274 deg   airspeed 9.104 -> 9.055   wind differs 2.082e-03 m/s
clang_O3_fma: difference from gcc_O3
   A t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   A t= 15.22  position differs  0.000e+00 m   bank   +3.390 ->   +3.390 deg   airspeed 7.429 -> 7.429   wind differs 0.000e+00 m/s
   A t= 25.22  position differs  4.285e+00 m   bank   -1.781 ->   -2.225 deg   airspeed 6.674 -> 6.613   wind differs 7.190e-04 m/s
   A t= 35.22  position differs  1.581e+01 m   bank   -4.364 ->   -4.694 deg   airspeed 6.737 -> 6.659   wind differs 1.776e-03 m/s
   A t= 45.22  position differs  3.220e+01 m   bank   +0.561 ->   +0.260 deg   airspeed 6.933 -> 7.115   wind differs 2.770e-03 m/s
   A t= 55.22  position differs  5.149e+01 m   bank   -2.760 ->   -1.885 deg   airspeed 6.730 -> 6.711   wind differs 2.607e-03 m/s
   A t= 65.22  position differs  6.938e+01 m   bank   -3.727 ->   -3.188 deg   airspeed 7.133 -> 7.038   wind differs 9.250e-04 m/s
   A t= 75.22  position differs  8.356e+01 m   bank   +4.600 ->   +5.594 deg   airspeed 6.783 -> 6.892   wind differs 2.109e-03 m/s
   B t=  1.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 5.697 -> 5.697   wind differs 0.000e+00 m/s
   B t=  2.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 4.628 -> 4.628   wind differs 0.000e+00 m/s
   B t=  3.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 6.128 -> 6.128   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   C t=  8.78  position differs  0.000e+00 m   bank   -0.093 ->   -0.093 deg   airspeed 11.505 -> 11.505   wind differs 0.000e+00 m/s
   C t= 18.78  position differs  2.958e+00 m   bank   -0.269 ->   -0.468 deg   airspeed 9.204 -> 9.177   wind differs 1.134e-03 m/s
   C t= 28.78  position differs  1.085e+01 m   bank   +0.093 ->   -0.175 deg   airspeed 9.605 -> 9.676   wind differs 1.950e-03 m/s
   C t= 38.78  position differs  2.169e+01 m   bank   +0.063 ->   +0.070 deg   airspeed 7.889 -> 7.879   wind differs 5.350e-04 m/s
   C t= 48.78  position differs  3.366e+01 m   bank   +1.517 ->   +1.409 deg   airspeed 8.745 -> 8.801   wind differs 2.000e-05 m/s
   C t= 58.78  position differs  4.713e+01 m   bank   +1.379 ->   +1.467 deg   airspeed 8.376 -> 8.461   wind differs 1.966e-03 m/s
   C t= 68.78  position differs  5.769e+01 m   bank   +0.173 ->   +0.273 deg   airspeed 9.104 -> 9.055   wind differs 2.081e-03 m/s
clang_libcxx: difference from gcc_O3
   A t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   A t= 15.22  position differs  1.197e+01 m   bank   +3.390 ->   +4.449 deg   airspeed 7.429 -> 7.768   wind differs 9.233e-01 m/s
   A t= 25.22  position differs  1.414e+01 m   bank   -1.781 ->   -1.493 deg   airspeed 6.674 -> 6.725   wind differs 2.139e+00 m/s
   A t= 35.22  position differs  2.058e+01 m   bank   -4.364 ->   +3.466 deg   airspeed 6.737 -> 6.754   wind differs 8.996e-01 m/s
   A t= 45.22  position differs  3.562e+01 m   bank   +0.561 ->   +3.922 deg   airspeed 6.933 -> 7.214   wind differs 1.473e+00 m/s
   A t= 55.22  position differs  5.948e+01 m   bank   -2.760 ->   -0.550 deg   airspeed 6.730 -> 7.315   wind differs 3.495e-01 m/s
   A t= 65.22  position differs  8.265e+01 m   bank   -3.727 ->   -0.055 deg   airspeed 7.133 -> 6.304   wind differs 2.729e+00 m/s
   A t= 75.22  position differs  1.006e+02 m   bank   +4.600 ->   +1.554 deg   airspeed 6.783 -> 7.027   wind differs 2.203e+00 m/s
   B t=  1.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 5.697 -> 5.697   wind differs 0.000e+00 m/s
   B t=  2.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 4.628 -> 4.628   wind differs 0.000e+00 m/s
   B t=  3.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 6.128 -> 6.128   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B t=  3.40  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t=  0.00  position differs  0.000e+00 m   bank   +0.000 ->   +0.000 deg   airspeed 0.000 -> 0.000   wind differs 0.000e+00 m/s
   C t=  8.78  position differs  5.044e+00 m   bank   -0.093 ->   +1.622 deg   airspeed 11.505 -> 11.726   wind differs 6.477e-01 m/s
   C t= 18.78  position differs  9.521e+00 m   bank   -0.269 ->   -0.474 deg   airspeed 9.204 -> 10.051   wind differs 1.851e+00 m/s
   C t= 28.78  position differs  1.368e+01 m   bank   +0.093 ->   +1.070 deg   airspeed 9.605 -> 8.792   wind differs 2.046e+00 m/s
   C t= 38.78  position differs  3.509e+01 m   bank   +0.063 ->   -0.689 deg   airspeed 7.889 -> 8.949   wind differs 7.376e-01 m/s
   C t= 48.78  position differs  6.537e+01 m   bank   +1.517 ->   -0.943 deg   airspeed 8.745 -> 10.083   wind differs 1.089e+00 m/s
   C t= 58.78  position differs  1.054e+02 m   bank   +1.379 ->   -0.134 deg   airspeed 8.376 -> 8.968   wind differs 6.278e-01 m/s
   C t= 68.78  position differs  1.641e+02 m   bank   +0.173 ->   +0.126 deg   airspeed 9.104 -> 8.915   wind differs 1.248e+00 m/s
```


Output (`repro_fixed.out`):

```
reference gcc_O3
   ('A', 0.0, [0.0, 0.0, -1.8], 0.0, 0.0, [-2.819242, 0.0, 0.0])
   ('A', 21.52, [52.319058205, 13.542715807, -30.025130986], 0.898889, 7.448465, [-6.367798, 0.081232, 0.030661])
   ('A', 31.52, [73.392784319, 12.742524786, -29.742333156], -2.041529, 7.258222, [-3.80926, -0.407821, 0.052671])
   ('A', 41.52, [97.924676651, 21.38353566, -30.228220936], -0.521037, 6.118528, [-4.49446, 0.801459, 0.060105])
   ('A', 51.52, [116.048805199, 36.177916113, -29.498763518], 5.492853, 7.054569, [-4.197947, 0.530932, -0.37171])
   ('A', 61.52, [139.832930569, 62.703594627, -30.056191157], -3.354071, 6.537997, [-4.812861, 1.621448, -0.298318])
   ('A', 71.52, [157.181162511, 101.232739036, -29.773670699], 1.65119, 7.151626, [-6.088297, -0.067412, -0.233945])
   ('A', 81.52, [157.399391517, 147.2006741, -28.798808914], 1.150317, 7.914296, [-3.505137, -0.289588, 0.263355])
   ('B', 1.0, [5.737662572, 0.0, -2.32669156], 0.0, 5.69714, [0.0, 0.0, 0.0])
   ('B', 2.0, [10.574888704, 0.0, -2.284487923], 0.0, 4.628354, [0.0, 0.0, 0.0])
   ('B', 3.0, [15.673208576, 0.0, -0.744857742], 0.0, 6.128228, [0.0, 0.0, 0.0])
   ('B', 3.4, [18.147630349, 0.0, -0.039117204], 0.0, 0.0, [0.0, 0.0, 0.0])
   ('B', 3.4, [18.147630349, 0.0, -0.039117204], 0.0, 0.0, [0.0, 0.0, 0.0])
   ('B', 'touchdown', 18.147630349, 1.622483835)
   ('C', 0.0, [0.0, 0.0, -1.8], 0.0, 0.0, [-2.819242, 0.0, 0.0])
   ('C', 10.64, [68.319529721, 9.690875373, -30.013255347], 1.430458, 11.463599, [-4.814361, 0.216651, 0.166508])
   ('C', 20.64, [109.117791036, 12.430856904, -30.006520187], 1.326629, 9.25029, [-5.448855, 0.600289, 0.09329])
   ('C', 30.64, [149.244051059, 21.616194882, -30.351110323], -0.134308, 8.394231, [-3.217503, 0.771816, 0.119186])
   ('C', 40.64, [193.266145985, 41.621725753, -30.419168385], 0.368877, 9.384411, [-5.269224, 0.111392, 0.228863])
   ('C', 50.64, [227.225572527, 68.924663164, -29.249037031], 1.060877, 8.857531, [-4.096778, 1.398347, -0.341242])
   ('C', 60.64, [268.199066913, 112.530877157, -30.177798205], 0.754919, 9.986703, [-5.415262, 1.970867, -0.338767])
   ('C', 70.64, [296.185385081, 171.365465756, -29.391647475], 1.217152, 10.42269, [-5.867723, 0.318557, -0.048798])
gcc_O0: difference from gcc_O3
   output identical in every printed digit
gcc_O3_fma: difference from gcc_O3
   A t= 41.52  position differs  3.269e-04 m   bank   -0.521 ->   -0.526 deg   airspeed 6.119 -> 6.118   wind differs 7.000e-06 m/s
   A t= 51.52  position differs  2.056e-03 m   bank   +5.493 ->   +5.493 deg   airspeed 7.055 -> 7.054   wind differs 1.000e-06 m/s
   A t= 61.52  position differs  3.865e-03 m   bank   -3.354 ->   -3.361 deg   airspeed 6.538 -> 6.537   wind differs 1.200e-05 m/s
   A t= 71.52  position differs  1.522e-02 m   bank   +1.651 ->   +1.648 deg   airspeed 7.152 -> 7.152   wind differs 7.000e-06 m/s
   A t= 81.52  position differs  3.655e-02 m   bank   +1.150 ->   +1.148 deg   airspeed 7.914 -> 7.914   wind differs 1.200e-05 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t= 20.64  position differs  2.003e-05 m   bank   +1.327 ->   +1.327 deg   airspeed 9.250 -> 9.250   wind differs 1.000e-06 m/s
   C t= 30.64  position differs  8.089e-04 m   bank   -0.134 ->   -0.134 deg   airspeed 8.394 -> 8.394   wind differs 1.000e-06 m/s
   C t= 40.64  position differs  7.587e-04 m   bank   +0.369 ->   +0.368 deg   airspeed 9.384 -> 9.384   wind differs 1.000e-06 m/s
   C t= 50.64  position differs  5.619e-04 m   bank   +1.061 ->   +1.061 deg   airspeed 8.858 -> 8.858   wind differs 1.000e-06 m/s
   C t= 60.64  position differs  2.201e-03 m   bank   +0.755 ->   +0.755 deg   airspeed 9.987 -> 9.987   wind differs 2.000e-06 m/s
   C t= 70.64  position differs  9.920e-03 m   bank   +1.217 ->   +1.217 deg   airspeed 10.423 -> 10.423   wind differs 1.000e-06 m/s
gcc_O3_ulp: difference from gcc_O3
   A t= 41.52  position differs  2.586e-03 m   bank   -0.521 ->   -0.523 deg   airspeed 6.119 -> 6.118   wind differs 7.000e-06 m/s
   A t= 51.52  position differs  1.750e-03 m   bank   +5.493 ->   +5.492 deg   airspeed 7.055 -> 7.055   wind differs 2.000e-06 m/s
   A t= 61.52  position differs  2.460e-04 m   bank   -3.354 ->   -3.366 deg   airspeed 6.538 -> 6.538   wind differs 3.000e-06 m/s
   A t= 71.52  position differs  7.762e-03 m   bank   +1.651 ->   +1.652 deg   airspeed 7.152 -> 7.152   wind differs 5.000e-06 m/s
   A t= 81.52  position differs  1.816e-02 m   bank   +1.150 ->   +1.149 deg   airspeed 7.914 -> 7.914   wind differs 8.000e-06 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t= 20.64  position differs  2.003e-05 m   bank   +1.327 ->   +1.327 deg   airspeed 9.250 -> 9.250   wind differs 1.000e-06 m/s
   C t= 30.64  position differs  8.089e-04 m   bank   -0.134 ->   -0.134 deg   airspeed 8.394 -> 8.394   wind differs 1.000e-06 m/s
   C t= 40.64  position differs  1.889e-04 m   bank   +0.369 ->   +0.368 deg   airspeed 9.384 -> 9.384   wind differs 2.000e-06 m/s
   C t= 50.64  position differs  1.138e-03 m   bank   +1.061 ->   +1.061 deg   airspeed 8.858 -> 8.858   wind differs 3.000e-06 m/s
   C t= 60.64  position differs  2.019e-03 m   bank   +0.755 ->   +0.754 deg   airspeed 9.987 -> 9.987   wind differs 4.000e-06 m/s
   C t= 70.64  position differs  3.142e-03 m   bank   +1.217 ->   +1.217 deg   airspeed 10.423 -> 10.423   wind differs 2.000e-06 m/s
clang_O3: difference from gcc_O3
   output identical in every printed digit
clang_O3_fma: difference from gcc_O3
   A t= 41.52  position differs  1.248e-04 m   bank   -0.521 ->   -0.521 deg   airspeed 6.119 -> 6.119   wind differs 2.000e-06 m/s
   A t= 51.52  position differs  2.449e-03 m   bank   +5.493 ->   +5.493 deg   airspeed 7.055 -> 7.055   wind differs 2.000e-06 m/s
   A t= 61.52  position differs  1.138e-03 m   bank   -3.354 ->   -3.362 deg   airspeed 6.538 -> 6.538   wind differs 9.000e-06 m/s
   A t= 71.52  position differs  3.496e-03 m   bank   +1.651 ->   +1.652 deg   airspeed 7.152 -> 7.152   wind differs 3.000e-06 m/s
   A t= 81.52  position differs  5.569e-03 m   bank   +1.150 ->   +1.150 deg   airspeed 7.914 -> 7.914   wind differs 2.000e-06 m/s
   B touchdown distance 18.147630 -> 18.147630 m, sink 1.622484 -> 1.622484 m/s
   C t= 30.64  position differs  2.708e-04 m   bank   -0.134 ->   -0.134 deg   airspeed 8.394 -> 8.394   wind differs 2.000e-06 m/s
   C t= 40.64  position differs  2.644e-03 m   bank   +0.369 ->   +0.369 deg   airspeed 9.384 -> 9.384   wind differs 0.000e+00 m/s
   C t= 50.64  position differs  8.592e-03 m   bank   +1.061 ->   +1.062 deg   airspeed 8.858 -> 8.858   wind differs 4.000e-06 m/s
   C t= 60.64  position differs  1.593e-02 m   bank   +0.755 ->   +0.754 deg   airspeed 9.987 -> 9.987   wind differs 2.000e-06 m/s
   C t= 70.64  position differs  1.772e-02 m   bank   +1.217 ->   +1.217 deg   airspeed 10.423 -> 10.423   wind differs 2.000e-06 m/s
clang_libcxx: difference from gcc_O3
   output identical in every printed digit
```

### 6.8 Seed sweeps of autopilot_test (E3, E4)

```
sh make_seeds.sh /work/AI-glider
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/seeds.cpp <the four libraries> -lm -o $WORK/E/seeds
./seeds holds 1 5 > seeds_holds_1_5.tsv; sh run_seeds.sh
python3 summarise.py seeds_holds_*.tsv; python3 summarise.py seeds_rescues_*.tsv        # seeds_summary_holds_rescues.out
python3 summarise.py seeds_broken_*.tsv; ... seeds_radio_*.tsv; ... seeds_two_1_100.tsv  # seeds_summary_other.out
awk -F'\t' '$8==0' seeds_broken_*.tsv                                                    # the two failing checks
```
Failing checks: `broken_50cm_fault2` (fault 2 is `Fault::Airspeed`), seed 25: 1.355818, seed 46: 1.393063, limit 1.35.
Over the 100 seeds: mean 1.213, standard deviation 0.059, six values above 1.30.

Output (`seeds_summary_other.out`):

```
=== broken
800 flights, 4800 checks, 2 failed checks in 2 flights
   broken_50cm_fault1              0 of   600 checks failed, in   0 of 100 flights
   broken_50cm_fault2              2 of   600 checks failed, in   2 of 100 flights
   broken_50cm_fault3              0 of   600 checks failed, in   0 of 100 flights
   broken_50cm_fault4              0 of   600 checks failed, in   0 of 100 flights
   broken_EasyStar_fault1          0 of   600 checks failed, in   0 of 100 flights
   broken_EasyStar_fault2          0 of   600 checks failed, in   0 of 100 flights
   broken_EasyStar_fault3          0 of   600 checks failed, in   0 of 100 flights
   broken_EasyStar_fault4          0 of   600 checks failed, in   0 of 100 flights
800 flights, 4800 checks, 2 failed checks in 2 flights
broken_50cm_fault1           keeps flying                               n=100  yes 100  no   0
broken_50cm_fault1           lowest speed, share of cruise              n=100  min    0.861  median    0.924  max    0.976  band [0.7, 1.1]  fails   0  smallest margin  30.9% of band
broken_50cm_fault1           highest speed, share of cruise             n=100  min    1.128  median    1.183  max    1.230  band [0.9, 1.35]  fails   0  smallest margin  26.6% of band
broken_50cm_fault1           height range, m                            n=100  min    0.855  median    1.453  max    2.047  band [0, 9]  fails   0  smallest margin   9.5% of band
broken_50cm_fault1           largest bank, deg                          n=100  min    2.584  median    3.901  max    5.172  band [0, 15]  fails   0  smallest margin  17.2% of band
broken_50cm_fault1           attitude error, deg                        n=100  min    0.990  median    1.570  max    2.440  band [0, 8]  fails   0  smallest margin  12.4% of band
broken_50cm_fault2           keeps flying                               n=100  yes 100  no   0
broken_50cm_fault2           lowest speed, share of cruise              n=100  min    0.779  median    0.918  max    1.041  band [0.7, 1.1]  fails   0  smallest margin  14.7% of band
broken_50cm_fault2           highest speed, share of cruise             n=100  min    1.062  median    1.215  max    1.393  band [0.9, 1.35]  fails   2  smallest margin  -9.6% of band
broken_50cm_fault2           height range, m                            n=100  min    0.721  median    1.426  max    2.164  band [0, 9]  fails   0  smallest margin   8.0% of band
broken_50cm_fault2           largest bank, deg                          n=100  min    2.357  median    3.763  max    4.909  band [0, 15]  fails   0  smallest margin  15.7% of band
broken_50cm_fault2           attitude error, deg                        n=100  min    0.274  median    0.662  max    1.330  band [0, 8]  fails   0  smallest margin   3.4% of band
broken_50cm_fault3           keeps flying                               n=100  yes 100  no   0
broken_50cm_fault3           lowest speed, share of cruise              n=100  min    0.872  median    0.928  max    0.971  band [0.7, 1.1]  fails   0  smallest margin  32.3% of band
broken_50cm_fault3           highest speed, share of cruise             n=100  min    1.128  median    1.176  max    1.244  band [0.9, 1.35]  fails   0  smallest margin  23.6% of band
broken_50cm_fault3           height range, m                            n=100  min    1.300  median    3.247  max    6.974  band [0, 9]  fails   0  smallest margin  14.4% of band
broken_50cm_fault3           largest bank, deg                          n=100  min    2.512  median    3.761  max    4.853  band [0, 15]  fails   0  smallest margin  16.7% of band
broken_50cm_fault3           attitude error, deg                        n=100  min    0.482  median    0.900  max    1.581  band [0, 8]  fails   0  smallest margin   6.0% of band
broken_50cm_fault4           keeps flying                               n=100  yes 100  no   0
broken_50cm_fault4           lowest speed, share of cruise              n=100  min    0.875  median    0.929  max    0.979  band [0.7, 1.1]  fails   0  smallest margin  30.2% of band
broken_50cm_fault4           highest speed, share of cruise             n=100  min    1.130  median    1.174  max    1.230  band [0.9, 1.35]  fails   0  smallest margin  26.7% of band
broken_50cm_fault4           height range, m                            n=100  min    0.876  median    1.416  max    2.024  band [0, 9]  fails   0  smallest margin   9.7% of band
broken_50cm_fault4           largest bank, deg                          n=100  min    2.457  median    3.729  max    4.864  band [0, 15]  fails   0  smallest margin  16.4% of band
broken_50cm_fault4           attitude error, deg                        n=100  min    0.483  median    0.893  max    1.631  band [0, 8]  fails   0  smallest margin   6.0% of band
broken_EasyStar_fault1       keeps flying                               n=100  yes 100  no   0
broken_EasyStar_fault1       lowest speed, share of cruise              n=100  min    0.882  median    0.929  max    0.969  band [0.7, 1.1]  fails   0  smallest margin  32.7% of band
broken_EasyStar_fault1       highest speed, share of cruise             n=100  min    1.097  median    1.150  max    1.205  band [0.9, 1.35]  fails   0  smallest margin  32.2% of band
broken_EasyStar_fault1       height range, m                            n=100  min    0.950  median    1.501  max    2.367  band [0, 9]  fails   0  smallest margin  10.6% of band
broken_EasyStar_fault1       largest bank, deg                          n=100  min    1.158  median    1.870  max    2.872  band [0, 15]  fails   0  smallest margin   7.7% of band
broken_EasyStar_fault1       attitude error, deg                        n=100  min    1.020  median    1.581  max    2.434  band [0, 8]  fails   0  smallest margin  12.7% of band
broken_EasyStar_fault2       keeps flying                               n=100  yes 100  no   0
broken_EasyStar_fault2       lowest speed, share of cruise              n=100  min    0.812  median    0.928  max    1.001  band [0.7, 1.1]  fails   0  smallest margin  24.8% of band
broken_EasyStar_fault2       highest speed, share of cruise             n=100  min    1.051  median    1.151  max    1.302  band [0.9, 1.35]  fails   0  smallest margin  10.8% of band
broken_EasyStar_fault2       height range, m                            n=100  min    0.807  median    1.369  max    2.176  band [0, 9]  fails   0  smallest margin   9.0% of band
broken_EasyStar_fault2       largest bank, deg                          n=100  min    0.896  median    1.438  max    2.404  band [0, 15]  fails   0  smallest margin   6.0% of band
broken_EasyStar_fault2       attitude error, deg                        n=100  min    0.201  median    0.620  max    1.579  band [0, 8]  fails   0  smallest margin   2.5% of band
broken_EasyStar_fault3       keeps flying                               n=100  yes 100  no   0
broken_EasyStar_fault3       lowest speed, share of cruise              n=100  min    0.890  median    0.943  max    0.982  band [0.7, 1.1]  fails   0  smallest margin  29.4% of band
broken_EasyStar_fault3       highest speed, share of cruise             n=100  min    1.093  median    1.140  max    1.198  band [0.9, 1.35]  fails   0  smallest margin  33.8% of band
broken_EasyStar_fault3       height range, m                            n=100  min    1.523  median    3.269  max    7.880  band [0, 9]  fails   0  smallest margin  12.4% of band
broken_EasyStar_fault3       largest bank, deg                          n=100  min    0.861  median    1.405  max    2.506  band [0, 15]  fails   0  smallest margin   5.7% of band
broken_EasyStar_fault3       attitude error, deg                        n=100  min    0.340  median    0.765  max    1.710  band [0, 8]  fails   0  smallest margin   4.3% of band
broken_EasyStar_fault4       keeps flying                               n=100  yes 100  no   0
broken_EasyStar_fault4       lowest speed, share of cruise              n=100  min    0.893  median    0.944  max    0.988  band [0.7, 1.1]  fails   0  smallest margin  28.1% of band
broken_EasyStar_fault4       highest speed, share of cruise             n=100  min    1.090  median    1.138  max    1.193  band [0.9, 1.35]  fails   0  smallest margin  34.9% of band
broken_EasyStar_fault4       height range, m                            n=100  min    0.869  median    1.402  max    2.324  band [0, 9]  fails   0  smallest margin   9.7% of band
broken_EasyStar_fault4       largest bank, deg                          n=100  min    0.831  median    1.410  max    2.503  band [0, 15]  fails   0  smallest margin   5.5% of band
broken_EasyStar_fault4       attitude error, deg                        n=100  min    0.351  median    0.775  max    1.679  band [0, 8]  fails   0  smallest margin   4.4% of band
=== radio
400 flights, 1200 checks, 0 failed checks in 0 flights
   radio_loss_50cm                 0 of   400 checks failed, in   0 of 100 flights
   motor_failure_50cm              0 of   200 checks failed, in   0 of 100 flights
   radio_loss_EasyStar             0 of   400 checks failed, in   0 of 100 flights
   motor_failure_EasyStar          0 of   200 checks failed, in   0 of 100 flights
400 flights, 1200 checks, 0 failed checks in 0 flights
radio_loss_50cm              autopilot keeps control                    n=100  yes 100  no   0
radio_loss_50cm              motor off                                  n=100  yes 100  no   0
radio_loss_50cm              lands softly                               n=100  yes 100  no   0
radio_loss_50cm              motor stays off on the ground              n=100  yes 100  no   0
motor_failure_50cm           glides: lowest speed, share of cruise      n=100  min    0.845  median    0.880  max    0.910  band [0.8, 1.1]  fails   0  smallest margin  14.9% of band
motor_failure_50cm           and lands                                  n=100  yes 100  no   0
radio_loss_EasyStar          autopilot keeps control                    n=100  yes 100  no   0
radio_loss_EasyStar          motor off                                  n=100  yes 100  no   0
radio_loss_EasyStar          lands softly                               n=100  yes 100  no   0
radio_loss_EasyStar          motor stays off on the ground              n=100  yes 100  no   0
motor_failure_EasyStar       glides: lowest speed, share of cruise      n=100  min    0.893  median    0.923  max    0.956  band [0.8, 1.1]  fails   0  smallest margin  31.1% of band
motor_failure_EasyStar       and lands                                  n=100  yes 100  no   0
=== two
200 flights, 600 checks, 0 failed checks in 0 flights
   two_broken_50cm                 0 of   300 checks failed, in   0 of 100 flights
   two_broken_EasyStar             0 of   300 checks failed, in   0 of 100 flights
200 flights, 600 checks, 0 failed checks in 0 flights
two_broken_50cm              airspeed tube recognised as failed         n=100  yes 100  no   0
two_broken_50cm              without speed it gives up                  n=100  yes 100  no   0
two_broken_50cm              a stick gives the pilot control            n=100  yes 100  no   0
two_broken_EasyStar          airspeed tube recognised as failed         n=100  yes 100  no   0
two_broken_EasyStar          without speed it gives up                  n=100  yes 100  no   0
two_broken_EasyStar          a stick gives the pilot control            n=100  yes 100  no   0
```


Output (`seeds_summary_holds_rescues.out`):

```
=== holds
630 flights, 12600 checks, 0 failed checks in 0 flights
   holds_50cm_wind0                0 of  2100 checks failed, in   0 of 105 flights
   holds_50cm_wind2                0 of  2100 checks failed, in   0 of 105 flights
   holds_50cm_wind4                0 of  2100 checks failed, in   0 of 105 flights
   holds_EasyStar_wind0            0 of  2100 checks failed, in   0 of 105 flights
   holds_EasyStar_wind2            0 of  2100 checks failed, in   0 of 105 flights
   holds_EasyStar_wind4            0 of  2100 checks failed, in   0 of 105 flights
630 flights, 12600 checks, 0 failed checks in 0 flights
holds_50cm_wind0             autopilot flies                            n=105  yes 105  no   0
holds_50cm_wind0             still flying                               n=105  yes 105  no   0
holds_50cm_wind0             level: lowest height, m                    n=105  min   -1.040  median   -0.230  max    0.576  band [-2.5, 2.5]  fails   0  smallest margin  29.2% of band
holds_50cm_wind0             level: highest height, m                   n=105  min   -0.514  median    0.302  max    1.122  band [-2.5, 2.5]  fails   0  smallest margin  27.6% of band
holds_50cm_wind0             level: lowest speed, share of cruise       n=105  min    0.955  median    0.988  max    1.027  band [0.85, 1.1]  fails   0  smallest margin  29.0% of band
holds_50cm_wind0             level: highest speed, share of cruise      n=105  min    0.981  median    1.015  max    1.053  band [0.9, 1.15]  fails   0  smallest margin  32.4% of band
holds_50cm_wind0             level: bank to the left, deg               n=105  min   -1.093  median   -0.241  max    1.095  band [-5, 5]  fails   0  smallest margin  39.1% of band
holds_50cm_wind0             level: bank to the right, deg              n=105  min   -0.848  median    0.000  max    1.377  band [-5, 5]  fails   0  smallest margin  36.2% of band
holds_50cm_wind0             estimate: attitude error, deg              n=105  min    0.227  median    0.684  max    1.508  band [0, 4]  fails   0  smallest margin   5.7% of band
holds_50cm_wind0             estimate: speed error, m/s                 n=105  min    0.043  median    0.118  max    0.297  band [0, 0.9]  fails   0  smallest margin   4.8% of band
holds_50cm_wind0             estimate: height error, m                  n=105  min    0.240  median    0.543  max    1.165  band [0, 2.5]  fails   0  smallest margin   9.6% of band
holds_50cm_wind0             estimate: position error, m                n=105  min    0.610  median    1.838  max    3.599  band [0, 7]  fails   0  smallest margin   8.7% of band
holds_50cm_wind0             circles                                    n=105  yes 105  no   0
holds_50cm_wind0             circle: least bank, deg                    n=105  min   -0.033  median    0.333  max    0.578  band [-5, 5]  fails   0  smallest margin  44.2% of band
holds_50cm_wind0             circle: most bank, deg                     n=105  min    0.684  median    0.941  max    1.222  band [-5, 5]  fails   0  smallest margin  37.8% of band
holds_50cm_wind0             circle: lowest height, m                   n=105  min   -1.301  median   -0.285  max    0.849  band [-3, 3]  fails   0  smallest margin  28.3% of band
holds_50cm_wind0             circle: highest height, m                  n=105  min   -0.705  median    0.297  max    1.649  band [-3, 3]  fails   0  smallest margin  22.5% of band
holds_50cm_wind0             circle: attitude error, deg                n=105  min    0.173  median    0.267  max    0.416  band [0, 4]  fails   0  smallest margin   4.3% of band
holds_50cm_wind0             stick back climbs                          n=105  yes 105  no   0
holds_50cm_wind0             pilot takes over                           n=105  yes 105  no   0
holds_50cm_wind2             autopilot flies                            n=105  yes 105  no   0
holds_50cm_wind2             still flying                               n=105  yes 105  no   0
holds_50cm_wind2             level: lowest height, m                    n=105  min   -1.679  median   -0.678  max    0.248  band [-3.5, 2.5]  fails   0  smallest margin  30.4% of band
holds_50cm_wind2             level: highest height, m                   n=105  min   -0.160  median    0.735  max    2.062  band [-2.5, 3.5]  fails   0  smallest margin  24.0% of band
holds_50cm_wind2             level: lowest speed, share of cruise       n=105  min    0.881  median    0.933  max    0.979  band [0.73, 1.1]  fails   0  smallest margin  32.7% of band
holds_50cm_wind2             level: highest speed, share of cruise      n=105  min    1.132  median    1.174  max    1.230  band [0.9, 1.31]  fails   0  smallest margin  19.4% of band
holds_50cm_wind2             level: bank to the left, deg               n=105  min   -4.903  median   -3.487  max   -2.108  band [-9, 5]  fails   0  smallest margin  29.3% of band
holds_50cm_wind2             level: bank to the right, deg              n=105  min    2.020  median    3.274  max    4.871  band [-5, 9]  fails   0  smallest margin  29.5% of band
holds_50cm_wind2             estimate: attitude error, deg              n=105  min    0.415  median    0.887  max    1.542  band [0, 5]  fails   0  smallest margin   8.3% of band
holds_50cm_wind2             estimate: speed error, m/s                 n=105  min    0.479  median    0.590  max    0.851  band [0, 1.6]  fails   0  smallest margin  30.0% of band
holds_50cm_wind2             estimate: height error, m                  n=105  min    0.233  median    0.540  max    1.129  band [0, 2.5]  fails   0  smallest margin   9.3% of band
holds_50cm_wind2             estimate: position error, m                n=105  min    0.606  median    1.802  max    3.595  band [0, 7]  fails   0  smallest margin   8.7% of band
holds_50cm_wind2             circles                                    n=105  yes 105  no   0
holds_50cm_wind2             circle: least bank, deg                    n=105  min   -4.677  median   -3.018  max   -2.031  band [-10, 5]  fails   0  smallest margin  35.5% of band
holds_50cm_wind2             circle: most bank, deg                     n=105  min    2.915  median    3.722  max    4.850  band [-5, 10]  fails   0  smallest margin  34.3% of band
holds_50cm_wind2             circle: lowest height, m                   n=105  min   -2.179  median   -0.684  max    0.350  band [-4, 3]  fails   0  smallest margin  26.0% of band
holds_50cm_wind2             circle: highest height, m                  n=105  min   -0.254  median    0.753  max    2.202  band [-3, 4]  fails   0  smallest margin  25.7% of band
holds_50cm_wind2             circle: attitude error, deg                n=105  min    0.280  median    0.425  max    0.656  band [0, 5.4]  fails   0  smallest margin   5.2% of band
holds_50cm_wind2             stick back climbs                          n=105  yes 105  no   0
holds_50cm_wind2             pilot takes over                           n=105  yes 105  no   0
holds_50cm_wind4             autopilot flies                            n=105  yes 105  no   0
holds_50cm_wind4             still flying                               n=105  yes 105  no   0
holds_50cm_wind4             level: lowest height, m                    n=105  min   -2.632  median   -1.323  max   -0.411  band [-4.5, 2.5]  fails   0  smallest margin  26.7% of band
holds_50cm_wind4             level: highest height, m                   n=105  min    0.207  median    1.281  max    3.102  band [-2.5, 4.5]  fails   0  smallest margin  20.0% of band
holds_50cm_wind4             level: lowest speed, share of cruise       n=105  min    0.780  median    0.864  max    0.949  band [0.61, 1.1]  fails   0  smallest margin  30.8% of band
holds_50cm_wind4             level: highest speed, share of cruise      n=105  min    1.261  median    1.346  max    1.454  band [0.9, 1.47]  fails   0  smallest margin   2.8% of band
holds_50cm_wind4             level: bank to the left, deg               n=105  min   -9.644  median   -6.695  max   -4.446  band [-13, 5]  fails   0  smallest margin  18.6% of band
holds_50cm_wind4             level: bank to the right, deg              n=105  min    4.239  median    6.360  max    9.626  band [-5, 13]  fails   0  smallest margin  18.7% of band
holds_50cm_wind4             estimate: attitude error, deg              n=105  min    1.041  median    1.735  max    2.718  band [0, 6]  fails   0  smallest margin  17.4% of band
holds_50cm_wind4             estimate: speed error, m/s                 n=105  min    0.847  median    1.107  max    1.478  band [0, 2.3]  fails   0  smallest margin  35.7% of band
holds_50cm_wind4             estimate: height error, m                  n=105  min    0.214  median    0.540  max    1.125  band [0, 2.5]  fails   0  smallest margin   8.6% of band
holds_50cm_wind4             estimate: position error, m                n=105  min    0.609  median    1.797  max    3.609  band [0, 7]  fails   0  smallest margin   8.7% of band
holds_50cm_wind4             circles                                    n=105  yes 105  no   0
holds_50cm_wind4             circle: least bank, deg                    n=105  min  -10.779  median   -6.561  max   -4.818  band [-15, 5]  fails   0  smallest margin  21.1% of band
holds_50cm_wind4             circle: most bank, deg                     n=105  min    4.911  median    6.350  max   10.227  band [-5, 15]  fails   0  smallest margin  23.9% of band
holds_50cm_wind4             circle: lowest height, m                   n=105  min   -3.679  median   -1.397  max   -0.280  band [-5, 3]  fails   0  smallest margin  16.5% of band
holds_50cm_wind4             circle: highest height, m                  n=105  min    0.079  median    1.412  max    2.979  band [-3, 5]  fails   0  smallest margin  25.3% of band
holds_50cm_wind4             circle: attitude error, deg                n=105  min    0.514  median    0.743  max    1.217  band [0, 6.8]  fails   0  smallest margin   7.6% of band
holds_50cm_wind4             stick back climbs                          n=105  yes 105  no   0
holds_50cm_wind4             pilot takes over                           n=105  yes 105  no   0
holds_EasyStar_wind0         autopilot flies                            n=105  yes 105  no   0
holds_EasyStar_wind0         still flying                               n=105  yes 105  no   0
holds_EasyStar_wind0         level: lowest height, m                    n=105  min   -1.060  median   -0.252  max    0.442  band [-2.5, 2.5]  fails   0  smallest margin  28.8% of band
holds_EasyStar_wind0         level: highest height, m                   n=105  min   -0.393  median    0.296  max    1.038  band [-2.5, 2.5]  fails   0  smallest margin  29.2% of band
holds_EasyStar_wind0         level: lowest speed, share of cruise       n=105  min    0.960  median    0.991  max    1.024  band [0.85, 1.1]  fails   0  smallest margin  30.3% of band
holds_EasyStar_wind0         level: highest speed, share of cruise      n=105  min    0.979  median    1.011  max    1.049  band [0.9, 1.15]  fails   0  smallest margin  31.6% of band
holds_EasyStar_wind0         level: bank to the left, deg               n=105  min   -1.308  median   -0.007  max    1.320  band [-5, 5]  fails   0  smallest margin  36.8% of band
holds_EasyStar_wind0         level: bank to the right, deg              n=105  min   -1.080  median    0.215  max    1.564  band [-5, 5]  fails   0  smallest margin  34.4% of band
holds_EasyStar_wind0         estimate: attitude error, deg              n=105  min    0.256  median    0.767  max    1.596  band [0, 4]  fails   0  smallest margin   6.4% of band
holds_EasyStar_wind0         estimate: speed error, m/s                 n=105  min    0.033  median    0.132  max    0.345  band [0, 0.9]  fails   0  smallest margin   3.7% of band
holds_EasyStar_wind0         estimate: height error, m                  n=105  min    0.253  median    0.520  max    1.134  band [0, 2.5]  fails   0  smallest margin  10.1% of band
holds_EasyStar_wind0         estimate: position error, m                n=105  min    0.553  median    1.735  max    3.595  band [0, 7]  fails   0  smallest margin   7.9% of band
holds_EasyStar_wind0         circles                                    n=105  yes 105  no   0
holds_EasyStar_wind0         circle: least bank, deg                    n=105  min   -0.103  median    0.123  max    0.320  band [-5, 5]  fails   0  smallest margin  46.8% of band
holds_EasyStar_wind0         circle: most bank, deg                     n=105  min    0.530  median    0.716  max    0.971  band [-5, 5]  fails   0  smallest margin  40.3% of band
holds_EasyStar_wind0         circle: lowest height, m                   n=105  min   -1.304  median   -0.295  max    0.858  band [-3, 3]  fails   0  smallest margin  28.3% of band
holds_EasyStar_wind0         circle: highest height, m                  n=105  min   -0.592  median    0.305  max    1.631  band [-3, 3]  fails   0  smallest margin  22.8% of band
holds_EasyStar_wind0         circle: attitude error, deg                n=105  min    0.174  median    0.311  max    0.508  band [0, 4]  fails   0  smallest margin   4.3% of band
holds_EasyStar_wind0         stick back climbs                          n=105  yes 105  no   0
holds_EasyStar_wind0         pilot takes over                           n=105  yes 105  no   0
holds_EasyStar_wind2         autopilot flies                            n=105  yes 105  no   0
holds_EasyStar_wind2         still flying                               n=105  yes 105  no   0
holds_EasyStar_wind2         level: lowest height, m                    n=105  min   -1.566  median   -0.607  max    0.129  band [-3.5, 2.5]  fails   0  smallest margin  32.2% of band
holds_EasyStar_wind2         level: highest height, m                   n=105  min    0.037  median    0.794  max    1.588  band [-2.5, 3.5]  fails   0  smallest margin  31.9% of band
holds_EasyStar_wind2         level: lowest speed, share of cruise       n=105  min    0.895  median    0.945  max    0.988  band [0.73, 1.1]  fails   0  smallest margin  30.4% of band
holds_EasyStar_wind2         level: highest speed, share of cruise      n=105  min    1.089  median    1.142  max    1.193  band [0.9, 1.31]  fails   0  smallest margin  28.6% of band
holds_EasyStar_wind2         level: bank to the left, deg               n=105  min   -2.209  median   -0.968  max    0.344  band [-9, 5]  fails   0  smallest margin  33.3% of band
holds_EasyStar_wind2         level: bank to the right, deg              n=105  min   -0.049  median    1.059  max    2.494  band [-5, 9]  fails   0  smallest margin  35.4% of band
holds_EasyStar_wind2         estimate: attitude error, deg              n=105  min    0.387  median    0.802  max    1.629  band [0, 5]  fails   0  smallest margin   7.7% of band
holds_EasyStar_wind2         estimate: speed error, m/s                 n=105  min    0.456  median    0.615  max    0.902  band [0, 1.6]  fails   0  smallest margin  28.5% of band
holds_EasyStar_wind2         estimate: height error, m                  n=105  min    0.254  median    0.521  max    1.115  band [0, 2.5]  fails   0  smallest margin  10.2% of band
holds_EasyStar_wind2         estimate: position error, m                n=105  min    0.543  median    1.725  max    3.598  band [0, 7]  fails   0  smallest margin   7.8% of band
holds_EasyStar_wind2         circles                                    n=105  yes 105  no   0
holds_EasyStar_wind2         circle: least bank, deg                    n=105  min   -1.460  median   -0.903  max   -0.405  band [-10, 5]  fails   0  smallest margin  36.0% of band
holds_EasyStar_wind2         circle: most bank, deg                     n=105  min    1.118  median    1.480  max    1.957  band [-5, 10]  fails   0  smallest margin  40.8% of band
holds_EasyStar_wind2         circle: lowest height, m                   n=105  min   -1.733  median   -0.711  max    0.318  band [-4, 3]  fails   0  smallest margin  32.4% of band
holds_EasyStar_wind2         circle: highest height, m                  n=105  min   -0.293  median    0.782  max    1.966  band [-3, 4]  fails   0  smallest margin  29.1% of band
holds_EasyStar_wind2         circle: attitude error, deg                n=105  min    0.321  median    0.499  max    0.716  band [0, 5.4]  fails   0  smallest margin   5.9% of band
holds_EasyStar_wind2         stick back climbs                          n=105  yes 105  no   0
holds_EasyStar_wind2         pilot takes over                           n=105  yes 105  no   0
holds_EasyStar_wind4         autopilot flies                            n=105  yes 105  no   0
holds_EasyStar_wind4         still flying                               n=105  yes 105  no   0
holds_EasyStar_wind4         level: lowest height, m                    n=105  min   -2.245  median   -1.198  max   -0.477  band [-4.5, 2.5]  fails   0  smallest margin  32.2% of band
holds_EasyStar_wind4         level: highest height, m                   n=105  min    0.481  median    1.415  max    2.589  band [-2.5, 4.5]  fails   0  smallest margin  27.3% of band
holds_EasyStar_wind4         level: lowest speed, share of cruise       n=105  min    0.803  median    0.897  max    0.958  band [0.61, 1.1]  fails   0  smallest margin  28.9% of band
holds_EasyStar_wind4         level: highest speed, share of cruise      n=105  min    1.199  median    1.270  max    1.372  band [0.9, 1.47]  fails   0  smallest margin  17.2% of band
holds_EasyStar_wind4         level: bank to the left, deg               n=105  min   -3.281  median   -2.037  max   -0.523  band [-13, 5]  fails   0  smallest margin  30.7% of band
holds_EasyStar_wind4         level: bank to the right, deg              n=105  min    0.654  median    2.094  max    3.634  band [-5, 13]  fails   0  smallest margin  31.4% of band
holds_EasyStar_wind4         estimate: attitude error, deg              n=105  min    0.709  median    1.144  max    2.045  band [0, 6]  fails   0  smallest margin  11.8% of band
holds_EasyStar_wind4         estimate: speed error, m/s                 n=105  min    0.882  median    1.136  max    1.485  band [0, 2.3]  fails   0  smallest margin  35.4% of band
holds_EasyStar_wind4         estimate: height error, m                  n=105  min    0.254  median    0.521  max    1.089  band [0, 2.5]  fails   0  smallest margin  10.2% of band
holds_EasyStar_wind4         estimate: position error, m                n=105  min    0.533  median    1.703  max    3.609  band [0, 7]  fails   0  smallest margin   7.6% of band
holds_EasyStar_wind4         circles                                    n=105  yes 105  no   0
holds_EasyStar_wind4         circle: least bank, deg                    n=105  min   -3.480  median   -2.180  max   -1.082  band [-15, 5]  fails   0  smallest margin  30.4% of band
holds_EasyStar_wind4         circle: most bank, deg                     n=105  min    1.604  median    2.403  max    7.508  band [-5, 15]  fails   0  smallest margin  33.0% of band
holds_EasyStar_wind4         circle: lowest height, m                   n=105  min   -2.542  median   -1.223  max   -0.179  band [-5, 3]  fails   0  smallest margin  30.7% of band
holds_EasyStar_wind4         circle: highest height, m                  n=105  min    0.073  median    1.338  max    2.789  band [-3, 5]  fails   0  smallest margin  27.6% of band
holds_EasyStar_wind4         circle: attitude error, deg                n=105  min    0.566  median    0.806  max    1.399  band [0, 6.8]  fails   0  smallest margin   8.3% of band
holds_EasyStar_wind4         stick back climbs                          n=105  yes 105  no   0
holds_EasyStar_wind4         pilot takes over                           n=105  yes 105  no   0
=== rescues
800 flights, 2400 checks, 0 failed checks in 0 flights
rescues_50cm_right           takes over in a steep turn                 n=200  yes 200  no   0
rescues_50cm_right           largest bank after 4 s, deg                n=200  min   31.961  median   33.318  max   34.699  band [20, 40]  fails   0  smallest margin  26.5% of band
rescues_50cm_right           height lost, m                             n=200  min    2.026  median    2.618  max    3.239  band [-5, 15]  fails   0  smallest margin  35.1% of band
rescues_50cm_left            takes over in a steep turn                 n=200  yes 200  no   0
rescues_50cm_left            largest bank after 4 s, deg                n=200  min   31.564  median   33.376  max   35.419  band [20, 40]  fails   0  smallest margin  22.9% of band
rescues_50cm_left            height lost, m                             n=200  min    2.154  median    2.599  max    3.643  band [-5, 15]  fails   0  smallest margin  35.8% of band
rescues_EasyStar_right       takes over in a steep turn                 n=200  yes 200  no   0
rescues_EasyStar_right       largest bank after 4 s, deg                n=200  min   31.115  median   31.965  max   33.098  band [20, 40]  fails   0  smallest margin  34.5% of band
rescues_EasyStar_right       height lost, m                             n=200  min    1.787  median    2.438  max    3.229  band [-5, 15]  fails   0  smallest margin  33.9% of band
rescues_EasyStar_left        takes over in a steep turn                 n=200  yes 200  no   0
rescues_EasyStar_left        largest bank after 4 s, deg                n=200  min   31.099  median   31.927  max   33.412  band [20, 40]  fails   0  smallest margin  32.9% of band
rescues_EasyStar_left        height lost, m                             n=200  min    1.760  median    2.445  max    3.154  band [-5, 15]  fails   0  smallest margin  33.8% of band
```

### 6.9 Statistics of gusts and sensor noise (Sound; not worth modelling)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/gust.cpp <the four libraries> -lm -o $WORK/E/gust && ./gust > gust.out
./sens_gcc stats > sens_stats.out
```

Output (`gust.out`):

```
gusts of Flight at mean wind 4 m/s, 4000 s at the simulator's 1 ms step, seed 1 (sd of an sd estimate here: about 3%)
north: mean -0.036, sd 0.796 m/s (code: 0.80), 1 ms increment rms 0.02529 m/s (sigma*sqrt(2 dt/tau) = 0.02530), autocorrelation at 0.5 s: 0.774 (exp(-lag/2 s) = 0.779) 1.0 s: 0.592 (exp(-lag/2 s) = 0.607) 2.0 s: 0.350 (exp(-lag/2 s) = 0.368) 4.0 s: 0.149 (exp(-lag/2 s) = 0.135)
east : mean +0.022, sd 0.799 m/s (code: 0.80), 1 ms increment rms 0.02530 m/s (sigma*sqrt(2 dt/tau) = 0.02530), autocorrelation at 0.5 s: 0.779 (exp(-lag/2 s) = 0.779) 1.0 s: 0.607 (exp(-lag/2 s) = 0.607) 2.0 s: 0.380 (exp(-lag/2 s) = 0.368) 4.0 s: 0.152 (exp(-lag/2 s) = 0.135)
down : mean -0.001, sd 0.320 m/s (code: 0.32), 1 ms increment rms 0.01012 m/s (sigma*sqrt(2 dt/tau) = 0.01012), autocorrelation at 0.5 s: 0.778 (exp(-lag/2 s) = 0.779) 1.0 s: 0.599 (exp(-lag/2 s) = 0.607) 2.0 s: 0.353 (exp(-lag/2 s) = 0.368) 4.0 s: 0.142 (exp(-lag/2 s) = 0.135)

the same recurrence at other step sizes (sigma 0.8 m/s, tau 2 s, 20000 s each): step, sd, exact sd sigma/sqrt(1-dt/(2 tau)), autocorrelation at 2 s
  dt 0.0005 s: sd 0.8006, exact 0.8001, autocorrelation at 2 s 0.367 (continuous: 0.368)
  dt 0.0010 s: sd 0.7980, exact 0.8001, autocorrelation at 2 s 0.365 (continuous: 0.368)
  dt 0.0050 s: sd 0.8050, exact 0.8005, autocorrelation at 2 s 0.370 (continuous: 0.368)
  dt 0.0200 s: sd 0.8053, exact 0.8020, autocorrelation at 2 s 0.373 (continuous: 0.368)
  dt 0.1000 s: sd 0.8129, exact 0.8102, autocorrelation at 2 s 0.352 (continuous: 0.368)
  dt 0.5000 s: sd 0.8597, exact 0.8552, autocorrelation at 2 s 0.323 (continuous: 0.368)

real	0m5.327s
user	0m3.653s
sys	0m0.128s
```


Output (`sens_stats.out`):

```
inertial, throttle 0: white noise per 200 Hz sample: gyro 0.0999 deg/s (code: 0.10), accel 0.0500 m/s2 (code: 0.05); offsets over 300 axis-seeds: gyro 0.479 deg/s rms (code: 0.5), accel 0.148 m/s2 rms (code: 0.15)
inertial, throttle 1: white noise per 200 Hz sample: gyro 0.6993 deg/s (code: 0.70), accel 0.5497 m/s2 (code: 0.55); offsets over 300 axis-seeds: gyro 0.479 deg/s rms (code: 0.5), accel 0.148 m/s2 rms (code: 0.15)

wander after power-on, standard deviation over 400 seeds (0.5 s means):
   t_s   gnss north m (stationary 1.2)   gnss height m (2.5)   barometer Pa (8)   expected share sqrt(1-exp(-2t/tau)) gnss, baro   north drift since t=3 s   baro drift since t=3 s, Pa
      3      0.338                           0.716                 1.100           0.308, 0.141                                     0.000                    0.000
     30      0.954                           2.027                 3.333           0.795, 0.426                                     0.947                    3.198
     60      1.212                           2.425                 4.514           0.930, 0.574                                     1.232                    4.491
    120      1.193                           2.279                 5.684           0.991, 0.742                                     1.249                    5.693
    180      1.184                           2.344                 6.980           0.999, 0.836                                     1.239                    6.954
    300      1.137                           2.488                 7.526           1.000, 0.930                                     1.179                    7.563
    660      1.220                           2.533                 7.738           1.000, 0.994                                     1.256                    7.799
white parts: gnss position 0.206 m (code 0.2, includes a little wander), barometer 1.502 Pa (code 1.5), airspeed tube 0.500 Pa (code 0.5), tube offset over seeds 0.304 Pa rms (code 0.3), compass 0.0100 (code 0.01)
```

### 6.10 Step size inside the closed loop; inputs held over a step; GNSS latency (Sound; not worth modelling)

```
X_SUBSTEPS=4 ./seeds_x holds 1 5 > x_substeps4.tsv        # compared with x_baseline.tsv in substeps.out
gcc -std=c17 -O2 -Isim/include $WORK/E/zoh.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/zoh && ./zoh > zoh.out
for g in 20 60 200 300; do X_GNSS=$g ./seeds_x holds 1 5 > x_gnss_$g.tsv; done   # x_gnss.out
```

Output (`substeps.out`):

```
airframe integrated in 4 steps of 0.25 ms instead of 1 step of 1 ms; 30 flights of 'holds' (seeds 1..5, wind 0, 2, 4, both airframes)
largest change of each test value (and as a share of its band):
   level: lowest height, m                     4.92e-04  ( 0.007% of band)  at holds_EasyStar_wind4 seed 3
   level: highest height, m                    4.01e-04  ( 0.006% of band)  at holds_50cm_wind4 seed 3
   level: lowest speed, share of cruise        1.52e-04  ( 0.031% of band)  at holds_50cm_wind4 seed 2
   level: highest speed, share of cruise       2.13e-04  ( 0.037% of band)  at holds_50cm_wind4 seed 3
   level: bank to the left, deg                2.81e-03  ( 0.016% of band)  at holds_50cm_wind4 seed 2
   level: bank to the right, deg               4.04e-03  ( 0.022% of band)  at holds_50cm_wind4 seed 3
   estimate: attitude error, deg               1.19e-03  ( 0.020% of band)  at holds_50cm_wind4 seed 2
   estimate: speed error, m/s                  2.11e-04  ( 0.009% of band)  at holds_50cm_wind4 seed 3
   estimate: height error, m                   8.60e-05  ( 0.003% of band)  at holds_EasyStar_wind0 seed 5
   estimate: position error, m                 4.37e-04  ( 0.006% of band)  at holds_50cm_wind4 seed 4
   circle: least bank, deg                     9.84e-03  ( 0.049% of band)  at holds_50cm_wind4 seed 1
   circle: most bank, deg                      9.33e-03  ( 0.047% of band)  at holds_50cm_wind4 seed 2
   circle: lowest height, m                    1.00e-03  ( 0.013% of band)  at holds_50cm_wind4 seed 5
   circle: highest height, m                   6.79e-04  ( 0.008% of band)  at holds_50cm_wind4 seed 2
   circle: attitude error, deg                 2.20e-04  ( 0.003% of band)  at holds_EasyStar_wind4 seed 3
failed checks: 0
```


Output (`zoh.out`):

```
50cm, 10 s of sinusoidal elevator, rudder and gust; reference at dt = 1/64 ms: bank -10.383 deg, speed 6.6760 m/s
   dt_ms   inputs sampled at    position error m   bank error deg   speed error m/s
    4.00   start of the step    3.519e-03         5.856e-02       6.661e-04
    4.00   middle of the step   1.391e-03         9.955e-04       6.656e-05
    2.00   start of the step    1.935e-03         2.853e-02       3.731e-04
    2.00   middle of the step   4.112e-05         1.325e-04       4.491e-06
    1.00   start of the step    1.128e-03         1.416e-02       1.844e-04
    1.00   middle of the step   1.950e-04         1.806e-04       6.433e-06
    0.50   start of the step    4.580e-04         6.989e-03       8.927e-05
    0.50   middle of the step   2.008e-05         2.324e-04       1.888e-06
    0.25   start of the step    2.293e-04         3.377e-03       4.375e-05
    0.25   middle of the step   1.810e-05         2.245e-04       3.053e-06
EasyStar, 10 s of sinusoidal elevator, rudder and gust; reference at dt = 1/64 ms: bank 15.009 deg, speed 11.9643 m/s
   dt_ms   inputs sampled at    position error m   bank error deg   speed error m/s
    4.00   start of the step    5.020e-02         2.226e-03       3.372e-04
    4.00   middle of the step   2.399e-04         1.950e-04       6.652e-05
    2.00   start of the step    2.529e-02         1.084e-03       1.528e-04
    2.00   middle of the step   4.442e-05         6.712e-06       3.368e-07
    1.00   start of the step    1.248e-02         5.631e-04       8.742e-05
    1.00   middle of the step   3.233e-04         5.989e-06       3.896e-06
    0.50   start of the step    6.105e-03         2.811e-04       4.514e-05
    0.50   middle of the step   1.766e-04         1.295e-05       3.473e-06
    0.25   start of the step    2.960e-03         1.358e-04       2.168e-05
    0.25   middle of the step   1.962e-04         8.712e-06       1.051e-06
servo filter: reaches 63.2% after 40 ms (continuous first-order lag: 40 ms); effective time constant 39.50 ms
```


Output (`x_gnss.out`):

```
== true GNSS latency 20 ms (estimator assumes 120)
30 flights, 600 checks, 0 failed checks in 0 flights
Traceback (most recent call last):
  File "/work/realism-review/E/summarise.py", line 35, in <module>
    print(f"   {tag:28s} {f:4d} of {n:5d} checks failed, in {len(s):3d} of {seeds} flights")
    ~~~~~^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
BrokenPipeError: [Errno 32] Broken pipe
    holds_50cm_wind0             estimate: attitude error, deg              n=  5  min    0.297  median    0.490  max    1.187  band [0, 4]  fails   0
    holds_50cm_wind0             estimate: speed error, m/s                 n=  5  min    0.059  median    0.129  max    0.232  band [0, 0.9]  fails  
    holds_50cm_wind0             estimate: position error, m                n=  5  min    1.035  median    1.857  max    2.814  band [0, 7]  fails   0
    holds_50cm_wind0             circle: attitude error, deg                n=  5  min    0.266  median    0.366  max    0.435  band [0, 4]  fails   0
    holds_50cm_wind4             estimate: attitude error, deg              n=  5  min    0.943  median    1.079  max    1.363  band [0, 6]  fails   0
    holds_50cm_wind4             estimate: speed error, m/s                 n=  5  min    0.978  median    1.200  max    1.297  band [0, 2.3]  fails  
    holds_50cm_wind4             estimate: position error, m                n=  5  min    1.126  median    1.863  max    2.797  band [0, 7]  fails   0
    holds_50cm_wind4             circle: attitude error, deg                n=  5  min    0.661  median    0.801  max    0.868  band [0, 6.8]  fails  
    holds_EasyStar_wind0         estimate: attitude error, deg              n=  5  min    0.385  median    0.591  max    1.231  band [0, 4]  fails   0
    holds_EasyStar_wind0         estimate: speed error, m/s                 n=  5  min    0.072  median    0.163  max    0.233  band [0, 0.9]  fails  
    holds_EasyStar_wind0         estimate: position error, m                n=  5  min    1.366  median    2.249  max    2.928  band [0, 7]  fails   0
    holds_EasyStar_wind0         circle: attitude error, deg                n=  5  min    0.374  median    0.400  max    0.491  band [0, 4]  fails   0
    holds_EasyStar_wind4         estimate: attitude error, deg              n=  5  min    0.827  median    1.409  max    1.938  band [0, 6]  fails   0
    holds_EasyStar_wind4         estimate: speed error, m/s                 n=  5  min    1.100  median    1.214  max    1.249  band [0, 2.3]  fails  
    holds_EasyStar_wind4         estimate: position error, m                n=  5  min    1.787  median    1.980  max    2.600  band [0, 7]  fails   0
    holds_EasyStar_wind4         circle: attitude error, deg                n=  5  min    0.673  median    0.810  max    0.999  band [0, 6.8]  fails  
== true GNSS latency 60 ms (estimator assumes 120)
30 flights, 600 checks, 0 failed checks in 0 flights
    holds_50cm_wind0             estimate: attitude error, deg              n=  5  min    0.360  median    0.430  max    1.150  band [0, 4]  fails   0
    holds_50cm_wind0             estimate: speed error, m/s                 n=  5  min    0.060  median    0.126  max    0.239  band [0, 0.9]  fails  
    holds_50cm_wind0             estimate: position error, m                n=  5  min    1.065  median    1.981  max    2.543  band [0, 7]  fails   0
    holds_50cm_wind0             circle: attitude error, deg                n=  5  min    0.229  median    0.345  max    0.392  band [0, 4]  fails   0
    holds_50cm_wind4             estimate: attitude error, deg              n=  5  min    0.636  median    1.310  max    1.509  band [0, 6]  fails   0
    holds_50cm_wind4             estimate: speed error, m/s                 n=  5  min    0.990  median    1.193  max    1.291  band [0, 2.3]  fails  
    holds_50cm_wind4             estimate: position error, m                n=  5  min    1.191  median    1.885  max    2.524  band [0, 7]  fails   0
    holds_50cm_wind4             circle: attitude error, deg                n=  5  min    0.588  median    0.786  max    0.817  band [0, 6.8]  fails  
    holds_EasyStar_wind0         estimate: attitude error, deg              n=  5  min    0.419  median    0.543  max    1.197  band [0, 4]  fails   0
    holds_EasyStar_wind0         estimate: speed error, m/s                 n=  5  min    0.072  median    0.160  max    0.234  band [0, 0.9]  fails  
    holds_EasyStar_wind0         estimate: position error, m                n=  5  min    1.471  median    1.946  max    2.580  band [0, 7]  fails   0
    holds_EasyStar_wind0         circle: attitude error, deg                n=  5  min    0.320  median    0.360  max    0.469  band [0, 4]  fails   0
    holds_EasyStar_wind4         estimate: attitude error, deg              n=  5  min    0.726  median    1.285  max    1.590  band [0, 6]  fails   0
    holds_EasyStar_wind4         estimate: speed error, m/s                 n=  5  min    1.089  median    1.208  max    1.264  band [0, 2.3]  fails  
    holds_EasyStar_wind4         estimate: position error, m                n=  5  min    1.570  median    1.913  max    2.399  band [0, 7]  fails   0
    holds_EasyStar_wind4         circle: attitude error, deg                n=  5  min    0.657  median    0.829  max    0.994  band [0, 6.8]  fails  
== true GNSS latency 200 ms (estimator assumes 120)
30 flights, 600 checks, 0 failed checks in 0 flights
Traceback (most recent call last):
  File "/work/realism-review/E/summarise.py", line 35, in <module>
    print(f"   {tag:28s} {f:4d} of {n:5d} checks failed, in {len(s):3d} of {seeds} flights")
    ~~~~~^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
BrokenPipeError: [Errno 32] Broken pipe
    holds_50cm_wind0             estimate: attitude error, deg              n=  5  min    0.320  median    0.582  max    1.194  band [0, 4]  fails   0
    holds_50cm_wind0             estimate: speed error, m/s                 n=  5  min    0.065  median    0.129  max    0.232  band [0, 0.9]  fails  
    holds_50cm_wind0             estimate: position error, m                n=  5  min    1.568  median    1.875  max    2.865  band [0, 7]  fails   0
    holds_50cm_wind0             circle: attitude error, deg                n=  5  min    0.276  median    0.318  max    0.328  band [0, 4]  fails   0
    holds_50cm_wind4             estimate: attitude error, deg              n=  5  min    2.607  median    2.885  max    3.270  band [0, 6]  fails   0
    holds_50cm_wind4             estimate: speed error, m/s                 n=  5  min    1.006  median    1.051  max    1.248  band [0, 2.3]  fails  
    holds_50cm_wind4             estimate: position error, m                n=  5  min    1.255  median    2.055  max    2.809  band [0, 7]  fails   0
    holds_50cm_wind4             circle: attitude error, deg                n=  5  min    0.773  median    0.863  max    1.004  band [0, 6.8]  fails  
    holds_EasyStar_wind0         estimate: attitude error, deg              n=  5  min    0.238  median    0.886  max    1.229  band [0, 4]  fails   0
    holds_EasyStar_wind0         estimate: speed error, m/s                 n=  5  min    0.073  median    0.157  max    0.232  band [0, 0.9]  fails  
    holds_EasyStar_wind0         estimate: position error, m                n=  5  min    1.086  median    1.822  max    3.029  band [0, 7]  fails   0
    holds_EasyStar_wind0         circle: attitude error, deg                n=  5  min    0.255  median    0.340  max    0.485  band [0, 4]  fails   0
    holds_EasyStar_wind4         estimate: attitude error, deg              n=  5  min    1.263  median    1.562  max    2.247  band [0, 6]  fails   0
    holds_EasyStar_wind4         estimate: speed error, m/s                 n=  5  min    1.072  median    1.115  max    1.277  band [0, 2.3]  fails  
    holds_EasyStar_wind4         estimate: position error, m                n=  5  min    1.476  median    1.816  max    2.665  band [0, 7]  fails   0
    holds_EasyStar_wind4         circle: attitude error, deg                n=  5  min    0.757  median    0.930  max    1.085  band [0, 6.8]  fails  
== true GNSS latency 300 ms (estimator assumes 120)
30 flights, 600 checks, 0 failed checks in 0 flights
Traceback (most recent call last):
  File "/work/realism-review/E/summarise.py", line 35, in <module>
    print(f"   {tag:28s} {f:4d} of {n:5d} checks failed, in {len(s):3d} of {seeds} flights")
    ~~~~~^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
BrokenPipeError: [Errno 32] Broken pipe
    holds_50cm_wind0             estimate: attitude error, deg              n=  5  min    0.534  median    0.794  max    1.294  band [0, 4]  fails   0
    holds_50cm_wind0             estimate: speed error, m/s                 n=  5  min    0.067  median    0.129  max    0.231  band [0, 0.9]  fails  
    holds_50cm_wind0             estimate: position error, m                n=  5  min    1.487  median    2.159  max    3.522  band [0, 7]  fails   0
    holds_50cm_wind0             circle: attitude error, deg                n=  5  min    0.454  median    0.465  max    0.598  band [0, 4]  fails   0
    holds_50cm_wind4             estimate: attitude error, deg              n=  5  min    3.248  median    3.927  max    4.099  band [0, 6]  fails   0
    holds_50cm_wind4             estimate: speed error, m/s                 n=  5  min    1.025  median    1.047  max    1.200  band [0, 2.3]  fails  
    holds_50cm_wind4             estimate: position error, m                n=  5  min    1.721  median    2.350  max    3.524  band [0, 7]  fails   0
    holds_50cm_wind4             circle: attitude error, deg                n=  5  min    0.875  median    1.003  max    1.344  band [0, 6.8]  fails  
    holds_EasyStar_wind0         estimate: attitude error, deg              n=  5  min    0.474  median    0.996  max    1.334  band [0, 4]  fails   0
    holds_EasyStar_wind0         estimate: speed error, m/s                 n=  5  min    0.071  median    0.158  max    0.237  band [0, 0.9]  fails  
    holds_EasyStar_wind0         estimate: position error, m                n=  5  min    1.113  median    2.644  max    3.894  band [0, 7]  fails   0
    holds_EasyStar_wind0         circle: attitude error, deg                n=  5  min    0.332  median    0.449  max    0.612  band [0, 4]  fails   0
    holds_EasyStar_wind4         estimate: attitude error, deg              n=  5  min    1.939  median    2.592  max    3.203  band [0, 6]  fails   0
    holds_EasyStar_wind4         estimate: speed error, m/s                 n=  5  min    1.066  median    1.110  max    1.202  band [0, 2.3]  fails  
    holds_EasyStar_wind4         estimate: position error, m                n=  5  min    1.534  median    2.203  max    3.184  band [0, 7]  fails   0
    holds_EasyStar_wind4         circle: attitude error, deg                n=  5  min    0.923  median    1.054  max    1.267  band [0, 6.8]  fails  
```

### 6.11 Cockpit (E5, E6, E7)

```
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include $WORK/E/camera.cpp simulator/src/scene.cpp <the four libraries> -lm -o $WORK/E/camera && ./camera > camera.out
gcc -std=c17 -O2 -Isim/include $WORK/E/mix.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/mix && ./mix > mix.out
python3 loop_emulation.py > loop_emulation.out
```
`camera` runs the repository's `CameraRig::update` and `view_projection`. `mix` is the flight model alone.
`loop_emulation.py` copies two rules of `main.cpp` and `flight.cpp` by hand and is not a run of the program.
Read, not run: `main.cpp` (`run`, the panel), `transmitter.cpp`, `renderer.cpp` (two buffers, flip-discard,
`Present(1, 0)`), the shaders.

Output (`camera.out`):

```
desk: picture 0.299 m high seen from 0.60 m = 28.0 deg, 1080 lines, 1.55 arcmin per line

50 cm glider, span 0.50 m, flying away from the pilot at 20 m height, wings level, seen from the pilot's position
  distance_m  field_of_view_deg  span_on_screen_lines  span_at_the_eye_deg  real_glider_deg  magnification  looks_as_far_as_m  horizon_in_picture
      19.1        23.6               67.5                  1.78                1.50          1.19            16.1          no
      19.8        22.9               67.5                  1.78                1.45          1.23            16.1          no
      20.6        22.0               67.5                  1.78                1.39          1.28            16.1          no
      22.2        20.5               67.5                  1.78                1.29          1.38            16.1          no
      25.3        18.0               67.5                  1.78                1.13          1.58            16.1          no
      29.0        15.7               67.5                  1.78                0.99          1.81            16.1          no
      37.3        12.2               67.5                  1.78                0.77          2.32            16.1          no
      46.3         9.9               67.5                  1.78                0.62          2.88            16.1          no
      65.1         7.0               67.5                  1.78                0.44          4.06            16.1          no
      84.5         5.7               63.9                  1.69                0.34          4.98            17.0          no
     104.1         5.7               51.9                  1.37                0.28          4.98            20.9          no
     153.6         5.7               35.2                  0.93                0.19          4.98            30.8          no
     203.3         5.7               26.6                  0.70                0.14          4.98            40.8          no
     303.1         5.7               17.8                  0.47                0.09          4.98            60.8          no

EasyStar 3, span 1.37 m, flying away from the pilot at 20 m height, wings level, seen from the pilot's position
  distance_m  field_of_view_deg  span_on_screen_lines  span_at_the_eye_deg  real_glider_deg  magnification  looks_as_far_as_m  horizon_in_picture
      19.1        23.6              184.3                  4.87                4.09          1.19            16.1          no
      19.8        22.9              184.4                  4.87                3.95          1.23            16.1          no
      20.6        22.0              184.4                  4.87                3.79          1.28            16.1          no
      22.2        20.5              184.4                  4.87                3.53          1.38            16.1          no
      25.3        18.0              184.4                  4.87                3.09          1.58            16.1          no
      29.0        15.7              184.4                  4.87                2.70          1.81            16.1          no
      37.3        12.2              184.4                  4.87                2.10          2.32            16.1          no
      46.3         9.9              184.4                  4.87                1.69          2.88            16.1          no
      65.1         7.0              184.4                  4.87                1.20          4.05            16.1          no
      84.5         5.7              174.6                  4.61                0.93          4.98            17.0          no
     104.1         5.7              141.7                  3.74                0.75          4.98            20.9          no
     153.6         5.7               96.0                  2.54                0.51          4.98            30.8          no
     203.3         5.7               72.6                  1.92                0.38          4.98            40.8          no
     303.1         5.7               48.7                  1.29                0.26          4.98            60.8          no

hand launch and climb straight ahead at 50% throttle (the climb of autopilot_test), 60 frames per second:
   t_s  distance_m  height_m  field_of_view_deg
    0.0       2.6      1.8       57.6
    2.0      14.7      4.7       31.2
    4.0      25.6      7.8       18.0
    6.0      35.8     11.2       12.9
    8.0      45.7     14.2       10.1
   10.0      55.0     17.6        8.4
   12.0      64.4     20.5        7.2
   14.0      73.8     23.6        6.2
   16.0      83.3     26.7        5.7
   18.0      92.5     29.1        5.7
   20.0     102.1     31.5        5.7
   22.0     112.0     34.4        5.7
   24.0     122.1     37.2        5.7
   26.0     132.5     39.8        5.7
   28.0     142.6     42.4        5.7
   30.0     151.7     45.2        5.7
   32.0     161.2     47.6        5.7
   34.0     170.8     50.4        5.7
   36.0     179.8     52.8        5.7
   38.0     189.3     55.7        5.7
share of the first 40 s: full 57.6 deg view 2%, zooming (glider drawn at constant size) 36%, at the 5.7 deg limit 62%
```


Output (`mix.out`):

```
EasyStar model from a steady glide, roll stick held; surfaces follow a 40 ms servo lag as in the simulator
  stick   surfaces             bank after 0.5 s   1 s      2 s     sideslip at 1 s deg   speed at 2 s
  0.20   aileron alone             8.4            14.8      30.6          5.3              8.89
  0.20   aileron and rudder       10.0            20.2      39.9          3.0              9.22
  0.35   aileron alone            14.7            26.2      55.2          8.6             10.21
  0.35   aileron and rudder       17.6            35.4      71.4          4.4             10.89
  0.60   aileron alone            25.3            46.3     109.0         11.8             12.83
  0.60   aileron and rudder       30.1            61.3     148.3          4.2             13.57
```


Output (`loop_emulation.out`):

```
frames/s  simulated s per real s  stick -> servo command, simulated ms: mean (min .. max)   wall ms until the frame holding the new command starts: mean (max)
    240       1.00                     7.9 (  -4.1 ..  19.9)                                10.1 (  20.8)
    144       1.00                     6.5 (  -6.9 ..  19.9)                                10.1 (  20.8)
     60       1.00                     1.7 ( -16.5 ..  19.9)                                11.1 (  33.3)
     30       1.00                    -6.8 ( -33.2 ..  19.9)                                16.6 (  33.3)
     20       1.00                   -15.0 ( -49.9 ..  19.6)                                25.0 (  50.0)
     15       0.75                   -14.8 ( -49.3 ..  19.5)                                33.6 (  66.7)
     10       0.50                   -15.0 ( -49.7 ..  19.7)                                50.0 ( 100.0)
      5       0.25                   -15.1 ( -49.6 ..  19.6)                                99.6 ( 200.0)
```

