# Verifier 3: engine, cockpit, validation and uncertainty (claims of specialists E and F)

Repository at b1a6712, read only. Everything I wrote is in `/work/realism-review/V3/`. "Own probe" means: written by me from the repository's code and linked against the prebuilt, unmodified libraries. Where I used a specialist's code I say so. I read no specialist's `report.md`. "The proposed change" is my reading of the obvious remedy, since the claims file states effects, not remedies.

Bottom line: nothing fell. Eight claims survived a real attempt unchanged (1, 2, 3, 4, 7, 8, 10, 11). Three need a number or a sentence corrected (5, 6, 9). The weakest is claim 6: its numbers reproduce, but its headline shares are set by where three range bounds were put.

---

```
Claim:     1 (E1, F1, B4, C2, C8) the hands-off throw is a knife edge
Verdict:   confirmed
Code:      yes. simulator/src/flight.cpp: kLaunchSpeed = 7.5, reset() sets quat_from_euler(0, 3 deg, 0), check_ground() calls it a crash at sink >= 2 m/s. sim/src/aircraft.c coefficients(): lift falls from C_Lmax to the flat-plate value across 3 deg.
Number:    every number reproduced with own probes on the stock library.
           Calm, 50 cm: 18.15 m, sink 1.622 m/s, top 2.52 m, slowest 4.530 m/s (claim 18.1 / 1.62 / 2.5 / 4.53). 7.5 / 5.905 = 1.27.
           Bank at release 0.01 deg: sink 2.453 m/s, bank reaches 22.8 deg (claim 2.45, 23). The edge is sharper than claimed: 0.001 deg already crashes, 0.0001 deg lands; and 10 deg lands again (sink 1.58).
           Wind, thrown level, landed of 50 seeds at 0.1/0.3/0.5/1/2/3/4 m/s: 8/11/10/11/14/10/10 (C: 11/14/10/10 at 1/2/3/4, exact). Seeds 1 to 40 at 2 m/s: 27 crash (E: 27). Seeds 1 to 30: 23 to 33% land at 0.3 to 4 m/s (F: same).
           5.5 to 6.5 m/s: 30 of 30 land at 0, 0.3 and 1 m/s (F: 100%). 8.0 m/s, calm, exactly level: crash, sink 2.453.
           EasyStar at 7.5 m/s: 30/30 at 1 m/s, 27/30 at 2 m/s (90%), 14/30 at 4 m/s (47%): exact.
           Held stall, exactly level start, +10 deg elevator: bank at 4 s = -57.4 / +57.5 / -57.0 / +56.5 deg for steps of 2 / 1 / 0.5 / 0.25 ms: the sign flips.
           Own derivation of why: largest wing angle of attack in the zoom is 8.76 deg against a stall onset of 8.475 deg (a = 4.363/rad, C_Lmax 0.95, zero lift at -4 deg).
Reality:   partly. That a glider thrown at 1.27 times trim speed zooms and stalls is ordinary. The knife edge itself is a property of three model choices, and I can show two of them by measurement:
           (a) the 3 deg stall blend. With 5 deg instead (patched copy, 30 seeds) landings at 0.3 m/s go from 7 to 29 of 30 and at 1 m/s from 8 to 20. In F's own 150 drawn airframes the calm throw fails only where the blend is under 3.5 deg (66% land) and lands in 97 to 100% above it. The width is unmeasured.
           (b) the binary 2 m/s rule. Every crash up to 0.5 m/s of wind is "sink >= 2" and nothing else. By v^2/2g, 2.0 m/s is a drop from 0.20 m, 2.45 m/s from 0.31 m, the "soft" 1.62 m/s from 0.13 m. For an 81 g foam glider that is no crash (from memory, unverified; no source opened). The stock 1.62 is itself the bottom of the phugoid, not a glide: trim sink is 0.855 m/s.
           (c) exact symmetry, so round-off is the only disturbance in calm air.
           At 4 m/s of wind the landing share stays between 23 and 53% whatever the blend (up to 12 deg) or throw speed (at 2 m/s: 33 to 50% at 7.5 m/s, 70 to 83% at 6.2 m/s): that part is gusts against the 2 m/s rule, not the stall.
Material:  yes. Over F's airframe spread the calm throw lands in 90%; 0.1 m/s of wind (gust sigma 0.02 m/s) cuts the stock airframe to 16%. Touches D8 (true for exactly one flight), D13 and D12.
Harm:      throwing at 6.2 m/s (50 cm) and 8.5 m/s (EasyStar) keeps flight_test and autopilot_test at 0 failures (distances 14.3 and 25.0 m in the 8 to 30 m band; the EasyStar is then 5 m from the upper edge). But a lower throw speed hides the sensitivity, it does not remove it: 19 to 23 of 30 land at 2 m/s and 9 to 12 at 4 m/s. Widening the stall blend changes D7 and D11 results and has no data behind it. Raising the 2 m/s limit would make the test pass for the wrong reason. A multi-seed test needs a stated pass share.
Evidence:  /work/realism-review/V3/c1_patched (output c1_patched.out):
             bank deg 0.0001    LANDED  dist= 18.15 sink=1.622 ... bankmax=  0.179
             bank deg 0.001     CRASHED dist= 15.77 sink=2.420 ... bankmax= 21.789
             bank deg 0.01      CRASHED dist= 15.65 sink=2.453 ... bankmax= 22.775
             bank deg 10        LANDED  dist= 18.05 sink=1.581
             speed 7.75  LANDED ... speed 8  CRASHED dist= 16.70 sink=2.453 bankmax= 20.277
             speed  6.00:    30    30    30    21    13     9   (wind 0, 0.3, 1, 2, 3, 4)
             speed  7.50:    30     7     8    10     7     7
           /work/realism-review/V3/c1_stock wind 50 (c1_stock_wind.out):
             50cm wind 0.1: landed 8/50 crashed 42 (sink>=2: 42, |bank|>=35: 0, pitch<=-25: 0, V>=10: 0)
             50cm wind 2.0: landed 14/50 ...   EasyStar wind 2.0: landed 45/50   EasyStar wind 4.0: landed 22/50
           /work/realism-review/V3/c1_blend (c1_blend.out):
             launch 7.5 m/s, stall blend  3.0 deg: landed of 30 at wind  0.0: 30  0.3:  7  1.0:  8  2.0: 10  4.0:  7
             launch 7.5 m/s, stall blend  5.0 deg: landed of 30 at wind  0.0: 30  0.3: 29  1.0: 20  2.0: 12  4.0:  8
```

```
Claim:     2 (E3) one seed is not one flight across compilers
Verdict:   confirmed
Code:      yes. simulator/src/sensors.h noise3() and the two GNSS lines in sensors.cpp draw three random numbers inside one argument list. Flight::step_wind() draws in separate statements, so the gust order is fixed for a given standard library; the claim lists it only for the libc++ case, which is right.
Number:    own probe, unmodified repository sources compiled three ways (g++ 13.3, clang++ 18.1.3, clang++ with libc++).
           First gyro offsets: g++ stores the three draws in reverse order, clang++ in order (first and third swapped), for seeds 1, 2 and 3. libc++ gives another sequence altogether.
           Whole flight, 50 cm, seed 1, wind 4 m/s: identical to the last digit until the autopilot is switched on (the scripted pilot uses the true state), then 4.284 m apart after 10 s and 83.534 m after 60 s (E: 4.3 and 83.5). Seeds 2 and 3: 0.13 and 2.5 m after 10 s.
           libc++: 2.26 m apart after 1 s, autopilot on at 19.24 s against 15.22 s.
           Sole cause between g++ and clang++: with the three draws put in separate statements, the two builds agree to 0.000000000 m at 80 s.
           Contraction: 0.0225 m after 60 s in my build against E's 8.5 cm. Different flags or reference time; immaterial either way.
           Not checked: the "about 1 cm" from maths-library differences (no second libm here), and MSVC.
Reality:   not a physics claim. Argument evaluation order is unspecified and std::normal_distribution is implementation-defined (C++ standard, from memory, unverified). Commit 10f782d says it happened: "Compilers draw different random numbers, so only Windows saw it."
Material:  the flights are statistically equivalent, so no realism result moves. What moves is every single-seed verdict: D6, D7, D9. With claim 10: the airspeed-fault case fails 2 of 100 seeds, so on another compiler "seed 11" is a fresh draw with about a 2% chance of failing.
Harm:      small and known. Sequencing the draws turns every g++ flight into the clang++ one. I ran the repository's tests on that copy: flight_test 0 failures, autopilot_test 0 failures, 520 of 745 printed values change. It does not cover libc++ or MSVC; that needs the repository's own normal generator on top of std::mt19937, which changes every seed once more.
Evidence:  /work/realism-review/V3/c2/c2_first_gcc and c2_first_clang:
             gcc    Sensors(2): draws in order -0.022565 +0.662448 -0.887490 ; gyro offset / 0.5deg -0.887490 +0.662448 -0.022565
             clang  Sensors(2): draws in order -0.022565 +0.662448 -0.887490 ; gyro offset / 0.5deg -0.022565 +0.662448 -0.887490
             libcxx Sensors(2): draws in order +0.662448 -0.022565 -0.460892
           /work/realism-review/V3/c2/fine_gcc_1.txt against fine_clang_1.txt, fine_fixed_1.txt, fine_fma_1.txt (position every 20 ms).
           /work/realism-review/V3/c2/autopilot_test_fixed_gcc -v: "0 failures".
```

```
Claim:     3 (E6) the roll stick reaches the rudder only inside the PC program
Verdict:   confirmed. The mix is a simulator-only convenience; no document tells the pilot to set it up.
Code:      yes. simulator/src/transmitter.cpp Transmitter::read(): "channels[YAW] = std::clamp(channels[YAW] + channels[ROLL], -1.0, 1.0);", for both airframes, keyboard and USB stick alike. supervisor/src/supervisor.c: servo_channel = {ROLL, PITCH, YAW, 6, 7}, and in pilot mode servo_us[i] = crsf_raw_to_us(pilot_raw[servo_channel[i]]). No mix.
           Documents: supervisor/README.md has the channel table (1 Roll to S1, 2 Pitch to S2, 4 Yaw to S3) and "connect both aileron servos to S1 with a Y-cable, the elevator to S2 and the rudder to S3". simulator/README.md says "the simulator adds the roll stick to the rudder. On the EasyStar 3 that stick moves ailerons and rudder together." The word "mix" occurs nowhere in README.md, Design/, flight/, supervisor/ or simulator/README.md.
Number:    own probe through the stock Flight class (supervisor, pulse widths, servo lag), from a settled glide at 8.03 m/s. 0.35 roll stick, bank after 1 s: 25.3 deg ailerons alone, 34.1 deg with the mix, +35% (E: 26.2 and 35.4, +35%). The small offset is the starting state. Peak sideslip 9.7 deg alone against 4.4 deg mixed. 50 cm: roll stick alone gives 0.02 deg after 1 s; with the mix 27.2 deg.
Reality:   holds for the chain. One correction of emphasis: the "50 cm glider on the real aircraft" is hypothetical. Design/small-glider.md dropped that design; the aircraft to be flown is the Ranger 600, which has ailerons. The live consequence is the other one: the pilot trains on a stand-in whose roll stick is a rudder, or on an EasyStar whose roll stick is ailerons plus rudder, and then flies ailerons alone.
Material:  as a number, no: +35% is the size of F's spread for roll rate per aileron angle (3.55 to 6.52 around 4.68, -24% to +39%). As structure, yes: the stick does something else, and the mix halves the sideslip the pilot would see in an aileron turn. Touches D13 and D12 only. The mix is outside the supervisor and the autopilot, so D1 to D11 are untouched. Note that autopilot_test sets c[ROLL] = c[YAW] by hand, so the tests fly the mixed configuration.
Harm:      removing the mix leaves the 50 cm model's left and right keys dead unless they are mapped to yaw. Documenting a transmitter mix instead would double the rudder whenever that transmitter is plugged into the simulator. Either way one of the two has to change; the tests bypass Transmitter and are unaffected.
Evidence:  /work/realism-review/V3/c3_mix (c3_mix.out):
             EasyStar roll 0.35 (real chain)       ail=+8.90 rud=+0.00 deg | bank after 0.5 s +13.97, 1.0 s +25.29 ...; peak sideslip 9.7 deg
             EasyStar roll 0.35 + mix (simulator)  ail=+8.90 rud=+8.90 deg | bank after 0.5 s +16.48, 1.0 s +34.11 ...; peak sideslip 4.4 deg
             50cm     roll 0.35 (real chain)       bank after ... 1.0 s  +0.02
```

```
Claim:     4 (E5) the pilot's view magnifies the glider up to 5 times
Verdict:   confirmed, by reading and arithmetic only. The viewer is Windows and Direct3D 12 and cannot run here.
Code:      yes. simulator/src/scene.cpp CameraRig::update(): eye at {-0.5, 1.7, -2.5}, half_height = clamp(4 / distance, 0.05, 0.55). simulator/src/main.cpp: airspeed printed with one decimal, red below 5.3 m/s (50 cm) and 6.8 m/s (EasyStar), which is 1.04 and 1.03 times the model's stall speed.
Number:    own arithmetic. Constant size on screen from 4/0.55 = 7.27 m to 4/0.05 = 80 m; beyond that 2 atan(0.05) = 5.72 deg. 24 inch 16:9 screen (0.2989 m high) at 0.60 m: magnification 1.18 at 19 m, 2.30 at 37 m, 4.05 at 65 m, 4.98 beyond 80 m (E: 1.19 / 2.3 / 4.06 / 4.98). Unity at 16.1 m. Horizon with the glider 20 m up: outside the picture for every horizontal distance below 366 m, so "19 to 300 m" holds with room.
           The factor depends on the assumed screen: about 3.5 on a 14 inch laptop at 0.5 m, 5.6 on a 27 inch screen at 0.6 m.
Reality:   holds by geometry. A real pilot judges distance from apparent size and attitude against the horizon; here size is constant from 7 to 80 m and the horizon is gone. The zoom is a deliberate answer to screen resolution: a 1080-line screen at 0.6 m shows about 1.55 arcmin per line against roughly 1 arcmin for the eye (from memory, unverified), which justifies a factor of 1.5 to 2, not 5 (own estimate).
Material:  not a model parameter, so the spread does not apply. Touches D13 (landing by eye) and D12; the airspeed readout is a cue the real pilot does not have.
Harm:      a true-scale view is not the fix: a 0.5 m glider at 80 m would be about 13 pixels wide on that screen and unreadable, harder than reality. A fixed moderate zoom, or keeping the horizon in the frame, costs less.
Evidence:  reading of scene.cpp and main.cpp; arithmetic: tan(half field) on the assumed screen = 0.1494/0.60 = 0.2491; magnification = 0.2491 / clamp(4/d, 0.05, 0.55); horizon outside when (20 - 1.7)/d_horizontal > tan(half field), i.e. d_horizontal < 18.3/0.05 = 366 m beyond 80 m, and always between 7.3 and 80 m.
```

```
Claim:     5 (F3, C6c) the tests accept airspeeds below the model's own stall speed, and the stall margin rests on one unmeasured number
Verdict:   confirmed, with the first half reworded
Code:      yes. simulator/tests/autopilot_test.cpp: holds() floor 0.85 - 0.06 x wind (0.85 / 0.73 / 0.61), broken_sensor 0.7, motor_failure 0.8. sim/src/aircraft.c max_lift 0.95 and 1.0. flight/src/control.c cruise 6.4 and 8.4 m/s.
Number:    own derivation and own probe on the stock library. Trimmed aircraft C_Lmax 0.9075 and 0.9959; level stall speed 5.098 and 6.606 m/s = 0.797 and 0.786 of cruise (F: 5.10, 6.61, 0.80, 0.79). Slowest steady glide in a slow elevator ramp: 5.07 and 6.59 m/s.
           Floors below it: 0.61 and 0.70 as claimed, and also the 2 m/s floor, 0.73, which the claim leaves out.
           Spread, 150 own draws from F's ranges with my own trim solver: cruise over stall 1.153 / 1.262 / 1.377, below 1.2 in 23.3% (+-3.5) (F: 1.149 / 1.272 / 1.386, 24%). C_Lmax carries 82% of the variance (F: 80%). With C_Lmax pinned at its nominal value the share below 1.2 drops to 3.3%.
Reality:   the second half holds by derivation: V_stall goes as sqrt(m / (S C_Lmax)); mass and area are bench measurements, C_Lmax of this wing at a Reynolds number near 40 000 is not.
           The first half is band arithmetic, not behaviour. In the stock test the lowest speeds are 0.835 to 1.018 of cruise; no flight comes within 5% of the stall speed. In 160 further flights (40 seeds, 2 and 4 m/s, both airframes) two 50 cm flights at 4 m/s dipped below 5.10 m/s, for 0.06 s at most, lowest 0.780. In 800 fault flights one dipped to 0.779. A 60 ms airspeed dip in a gust is not a stall. So: the floors could not detect flight below stall speed, and nothing in the nominal model goes there.
Material:  the claim is the spread. Touches D11 and D4 (cruise 6.4 m/s chosen against a stall of "about 5.1"), then D2 and D6. If the C_Lmax range reached down to 0.70 (see claim 6), the share below 1.2 would be about 40% (own calculation); 30 own draws with C_Lmax 0.70 to 0.80 give 1.072 / 1.144 / 1.186.
Harm:      moving the floors up to 0.80 would make the tests seed-dependent: the nominal margin is 0.04 to 0.05 of cruise, and about 1 flight in 20 at 4 m/s touches 0.78 for a few hundredths of a second. A floor on time spent below stall speed, or on angle of attack, would not have that problem.
Evidence:  /work/realism-review/V3/c5_stall (c5_stall.out):
             50 cm: (a) trimmed aircraft C_Lmax = 0.9075 ... level-flight stall speed = 5.098 m/s = 0.797 of cruise 6.4 (cruise/stall 1.255)
             EasyStar: ... level-flight stall speed = 6.606 m/s = 0.786 of cruise 8.4 (cruise/stall 1.271)
           /work/realism-review/V3/c5_floor 40 (c5_floor.out):
             50cm wind 4: 40 seeds; lowest airspeed below the 1-g stall speed ... in 2 flights; lowest of all 0.780 of cruise; longest time below in one flight 0.06 s; below the test floor 0.61: 0
           python3 -I /work/realism-review/V3/f6/an_ol.py o_a50_base.csv a50:
             cruise / stall   nominal 1.255 | p5 1.153  p50 1.262  p95 1.377 ;  cruise below 1.2 x stall: 23.3% (+-3.5)
```

```
Claim:     6 (F4) over the plausible parameter spread the feedback scenarios hold
Verdict:   confirmed with a corrected number. The arithmetic is right; the headline is conditional on three range bounds and on a subset of the test; one sentence is wrong for the 50 cm glider.
Code:      yes, the machinery is sound. F's patch script, run into my own directory, gives files byte-identical to F's. The repository's autopilot_test.cpp built against those patched copies prints the same 745 lines as the stock library, byte for byte; flight_test likewise (41 lines).
Number:    (a) rerun of theirs: rows 0 to 9 of the 50 cm Monte Carlo with my build of F's driver: 1380 records identical to F's file.
           (b) own verdict rule on F's result files: 90.7 / 6.0 / 3.3% (pass / band / lost) and 96.7 / 3.3 / 0%; world 51% and 60%, no 50 cm flight lost; rescue height 2.29 / 2.67 / 3.36 m. All as claimed.
           (c) own draws (own generator and seed, own trim solver, F's ranges, F's driver): 50 cm, 60 airframes: 95.0 / 5.0 / 0%. EasyStar, 60 airframes: 90.0 / 10.0 / 0%. World, 30 draws each: 63% and 73% pass, nothing lost. Rescue height 2.28 / 2.78 / 3.35 m. Compatible with F within sampling error (about 3 points on 60, 9 on 30); the EasyStar is the outlier, 6 band failures against 2 expected, all with C_Lmax below 0.95.
           Corrections:
           1. "Every autopilot_test check" is 64 checks and 10 set-up conditions from 8 flights per airframe (holds at 0 and 4 m/s with seed 1, two rescues, radio loss, GNSS and airspeed faults, motor failure; the world runs swap motor failure for barometer and compass faults: 74 checks, 9 flights). The stock test prints 691 checks: 15 holds flights per airframe, double faults and more.
           2. "Gust intensity is the constant that breaks bands" is half the story for the 50 cm glider. In F's own file 19 of the 49 failing rows fail only in calm air, where gusts are zero by construction: the 3 m height band while circling, every one with barometer error at 2.4 times nominal or more. Mine: 5 of 11. For the EasyStar the sentence holds (0 of 40).
           3. The shares are for airframes whose tail incidence was re-solved to the nominal trim speed. As drawn, F's own table has a trim speed of 15 m/s at the 95th percentile and a static margin of -1.2 chords at the 5th.
Reality:   the five ranges I find least defensible, and what each does to the headline:
           1. C_Lmax, 50 cm 0.80 to 1.15 around 0.95, EasyStar 0.90 to 1.25 around 1.0. Too narrow at the bottom, and for the EasyStar one-sided (-10%, +25%). Thin wings near Re 40 000 can sit at 0.7 to 0.8 (from memory, unverified). Measured: 30 own 50 cm draws with C_Lmax 0.70 to 0.80: 40% pass, 13% band, 47% lost. 30 EasyStar draws with 0.80 to 0.90: 33% pass, 63% band, 3% lost. Extending each range down by 0.10 would put the headlines near 80% pass and 12% lost (50 cm) and 81% pass (EasyStar). Caveat: those airframes glide at 1.05 times stall because trim and cruise speed were kept; a builder would fly faster. That is D4, not a sampling artefact.
           2. Gust intensity, 0.5 to 1.75. The upper bound sets the world headline. From F's files the 50 cm pass share by gust factor is 83 / 67 / 60 / 50 / 14% in steps of 0.25 from 0.5, the EasyStar 100 / 100 / 80 / 42 / 0%. An upper bound of 1.25 gives about 70% and 93%; 2.5 gives at most about 40% for both. The nominal 0.20 x wind matches the military low-altitude turbulence model at 10 to 30 m (own calculation from the formula, from memory, unverified); over trees or buildings twice that is ordinary, so 1.75 is if anything low.
           3. Gust time constant, 1 to 6 s. Too short at the top. The same turbulence model gives a horizontal length scale of 62 m at 10 m height and 154 m at 30 m, that is 10 to 24 s at 6.4 m/s (own calculation, formula from memory, unverified). Measured, paired draws with 6 to 20 s: 50 cm pass 63% to 83%, EasyStar 73% to 83%. Slow gusts are easier for the controller, so here the range errs on the pessimistic side.
           4. Barometer error, 0.5 to 3.0 times 8 Pa of wander. The upper end is the whole dynamic pressure at cruise (25 Pa). Everything at 2.5 or more fails the 3 m calm-air band (F: 0% pass; mine 0 of 5). This bound alone is worth about 19 points of the 49% failing.
           5. Tail arm and tail areas of the 50 cm glider, +-3% (EasyStar +-15%). Too narrow for a model that stands in for another aircraft. But it does not move the headline: 30 own draws with +-15% area and +-10% arm give 96.7% pass, 3.3% lost.
           Not movers for this headline, from F's files: Oswald factor (87 / 94 / 90% across its range) and stall blend width (84% below 3.5 deg, 90 to 94% above).
Material:  touches D4, D5, D6, D7, D9, D2. Inside F's ranges the rescue result is robust: 4.5 m at worst in 240 own rescues against a 15 m band. Below them it is not: with C_Lmax 0.70 to 0.80, 20 of 60 rescues never reached their starting condition and two lost 13.0 and 18.2 m.
Harm:      the finding invites the conclusion "the autopilot is robust". It is, to mass, inertia, geometry, control power and thrust. It is not shown for a wing that stalls earlier than assumed, and the world result is a statement about where the gust and barometer bounds were put.
Evidence:  cmp of /work/realism-review/V3/f6/aircraft_F.c, flight_F.cpp, sensors_F.cpp with F's: identical. diff of autopilot_F.out with ../autopilot_v.out: empty.
           python3 -I /work/realism-review/V3/f6/cond.py <results> <samples> max_lift ...:
             cl_mc_a50.csv (F): 150 rows; pass 90.7%  band 6.0%  flight lost 3.3%
             cl_a50_base_ab.csv (mine): 60 rows; pass 95.0%  band 5.0%  flight lost 0.0%
             cl_es_base_ab.csv (mine): 60 rows; pass 90.0%  band 10.0%  flight lost 0.0% ; max_lift in [-1e+09, 0.95): 9 rows pass 33.3%
             cl_a50_lowcl.csv: 30 rows; pass 40.0%  band 13.3%  flight lost 46.7%
             cl_es_lowcl.csv: 30 rows; pass 33.3%  band 63.3%  flight lost 3.3%
             cl_w_a50_base.csv: pass 63.3% ; cl_w_a50_tau.csv: pass 83.3% ; cl_w_es_base.csv: 73.3% ; cl_w_es_tau.csv: 83.3%
             cl_a50_tail.csv: 30 rows; pass 96.7%  band 0.0%  flight lost 3.3%
           F's world file: "rows 100 failing 49 | failing only in calm air (holds at wind 0): 19 | ... calm-only baro_scale mean 2.67 ... min baro_scale 2.44"
```

```
Claim:     7 (F2) fallback bank is a steep function of rudder angle
Verdict:   confirmed
Code:      yes. simulator/src/flight.cpp sets fallback_us[kRudderServo] = 1520, which is 1 deg of rudder.
Number:    own probe on the stock library, 60 s of fixed rudder from the trimmed glide. 50 cm: 0.5 deg gives 4.8 deg of bank; 1: 9.7; 2: 21.0; 3: 37.0 (sink 1.59); 4: 58.2 (sink 3.57); 5: 68.8 (13.92 m/s, sink 6.04). EasyStar: 1: 15.7; 2: 24.9; 4: 40.1 (sink 2.12). Every figure exact.
           Spread, 150 own draws per airframe: bank at 1 deg 7.1 / 9.7 / 14.0 deg (50 cm) and 9.9 / 16.9 / 27.1 deg (EasyStar) (F: 6.9 / 10.1 / 14.1 and 9.7 / 16.5 / 28.0). Critical angle 3 deg or less in 18.0% (+-3.1) of 50 cm airframes (F: 22%); same within sampling error.
           One wording point: "spiral dive" here is a steady steep spiral. Bank at 120 s equals bank at 60 s in every row; nothing diverges. It ends in a crash by the simulator's rule all the same once sink passes 2 m/s (between 3 and 3.5 deg).
Reality:   not checkable against data here. The steepness is the model's: about 10 deg of bank per degree of rudder near the fallback setting.
Material:  yes. One degree of rudder is about 0.26 mm at the trailing edge of a 15 mm rudder (own estimate), below what a linkage holds. A 1 deg centring error doubles or cancels the fallback bank, and 2 deg more reaches the 3 deg at which almost a fifth of plausible airframes end in the steep spiral. Touches D1.
Harm:      none from the finding. A smaller fallback angle would trade this for a wider circle in wind, which was not examined.
Evidence:  /work/realism-review/V3/c7_rudder (c7_rudder.out):
               1.00     9.7   6.06   0.89  |    9.7   6.06   0.89
               3.00    37.0   8.11   1.59  |   37.0   8.11   1.59
               4.00    58.2  11.37   3.57  |   58.2  11.37   3.57
               5.00    68.8  13.92   6.04  |   68.8  13.92   6.04
           an_ol.py o_a50_base.csv a50: "bank after 60 s of 1 deg rudder  nominal 9.721 | p5 7.055 p50 9.667 p95 13.979"; "histogram {3: 27, 4: 60, 5: 45, 6: 18}; <= 3 deg in 18.0%"
```

```
Claim:     8 (F6, B9) the 50 cm glider stands in for the Ranger 600 in speed only
Verdict:   confirmed
Code:      yes. Design/small-glider.md: the aircraft to be flown is the Ranger 600 Stunt with ailerons, elevator, rudder and a pusher propeller; the 50 cm design was dropped. sim/src/aircraft.c aircraft_50cm_config: 4 and 16 deg of dihedral, no ailerons.
Number:    own probe on the stock library: own trim by force balance, spiral root fitted to the bank history, airframe built from the claim's description (span 0.60, chord 0.09, 85 g, tail volumes kept, inertia scaled).
           Stand-in: spiral root -0.437 /s in the glide, -0.244 /s level; 1 deg of rudder gives 9.7 deg. Ranger-like with 5 deg: +0.004 and +0.128 /s (F: +0.004, +0.135); 21.8 deg. With 3 deg: 28.2 deg. All as claimed.
           B's variants on the 50 cm planform: 4/8 deg -0.118 /s (exact); 3/3 deg +0.086 (B: +0.095); 0/0 deg +0.232 (B: +0.246). Within 10%.
           Carry-over: stall speed 5.18 to 5.25 against 5.10 m/s (+1.6 to +2.9%), level power 3.16 against 3.14 W, endurance 70 against 71 min. Inside 4% as claimed.
           Outside the claim's list: the glide ratio does not carry over (8.04 against 6.83, +18%), nor full-throttle power with the 65 mm propeller (10.75 against 8.73 W, +23%).
Reality:   the direction is safe, the Ranger's own numbers are not. The stand-in's polyhedral, 4 deg inboard and 16 deg outboard of mid semi-span, is worth roughly 13 deg of plain dihedral (own estimate, weighting by span position), far more than an aileron model carries. But the Ranger's actual dihedral, tail volumes and inertia are not in the repository, so this shows the model's sensitivity to dihedral, not the Ranger's modes.
Material:  yes, well outside the spread: 21.8 deg against a 95th percentile of 14.1; spiral root +0.004 against -0.588 to -0.264. Touches D14, and through it D1 and D12: on the Ranger-like airframe 1 deg of rudder gives more than twice the bank, while with 3 deg of dihedral no rudder angle up to the largest tried ends in the steep spiral. Neither half of D1 transfers.
Harm:      a Ranger parameter set needs numbers nobody has measured (dihedral, aileron power, inertia). Without them it would be a third unvalidated model with test bands fitted to its own output.
Evidence:  /work/realism-review/V3/c8_ranger (c8_ranger.out):
             50 cm stand-in (4/16 deg)     ... spiral root glide -0.437 /s, level -0.244 /s | 1 deg rudder: bank   9.7 deg | stall 5.10 m/s | level at 6.4: ... 3.14 W, 71 min
             50 cm planform, dihedral 4/8  ... spiral root glide -0.118 /s
             Ranger-like, dihedral 5/5     ... L/D 8.04 | spiral root glide +0.004 /s, level +0.128 /s | 1 deg rudder: bank  21.8 deg | stall 5.18 m/s | ... 3.16 W, 70 min
             Ranger-like, dihedral 3/3     ... 1 deg rudder: bank  28.2 deg
```

```
Claim:     9 (F8) aircraft_test checks the model against sizing.py, which shares its assumptions
Verdict:   confirmed with a corrected number (9% becomes 5 to 9%)
Code:      yes. sizing/sizing.py: CL_MAX = 0.95, OSWALD = 0.85, STALL_MARGIN = 1.25, profile drag 0.022 and 0.035 scaled with (Re/50e3)^-0.5, parasite drag 0.012 and 0.020, avionics 0.6 + 0.75 = 1.35 W. sim/src/aircraft.c uses the same C_Lmax, Oswald factor and scaling, and the midpoints 0.028 and 0.016. sim/tests/aircraft_test.c names the script in its labels: "trim airspeed (sizing: 6.2)", "glide ratio (sizing: 7.0 to 9.3)", "full-throttle power (sizing: 7 to 10)". The glide ratio floor in the test is 6.5, below the script's pessimistic 7.0: the band was widened to admit the model.
Number:    glide ratio 6.830 (own driver); 7.755 with tail profile drag set to zero (F: 6.83 and 7.76). Own hand estimate of the tail's share of drag, about 12%, gives 7.78.
           Share passing every aircraft_test band, 150 own draws per airframe: 5.3% (+-1.8) for the 50 cm glider and 15.3% (+-2.9) for the EasyStar (F: 9.3% and 18%). Pooled with F's 300 the 50 cm figure is 8%. "Fewer than one in ten" stands.
Reality:   holds. Agreement between two calculations that share C_Lmax, Oswald factor and drag scaling is not evidence about the aircraft. The low pass share shows what the bands are: the nominal sits at the edge of several (glide ratio 6.83 in 6.5 to 9.3; spiral speed 13.9 in 12 to 30; climb 2.27 in 2 to 4), so they detect a change of the model, not an error of it.
Material:  the claim is about the spread. Touches D10 (climb, power, 41 to 64 min) and D3.
Harm:      widening the bands until the spread passes would empty the test. Keep it as a regression test and say so; validation needs a measured glide.
Evidence:  python3 -I /work/AI-glider/sizing/sizing.py: "our own 50 cm" 6.2 m/s, L/D 9.3 and 7.0, climb 6.8 and 10.1 W.
           /work/realism-review/V3/f6/c_ol a50 <F's ranger.csv>: "nominal ... glide ratio 6.830"; "a50_tail_cd0_zero ... glide ratio 7.755"
           an_ol.py o_a50_base.csv a50: "every aircraft_test band passes: 5.3% (+-1.8)"; t_glide_ratio pass 55.3%, t_rudder5_airspeed 43.3%, t_climb_rate 56.0%, t_climb_power 62.7%
           an_ol.py o_es_base.csv es: "every aircraft_test band passes: 15.3% (+-2.9)"
```

```
Claim:     10 (E4) fault verdicts rest on one seed each
Verdict:   confirmed
Code:      yes. simulator/tests/autopilot_test.cpp runs each fault once with seed 11 and each rescue with seed 13.
Number:    own probe on the stock library. 800 fault flights (2 airframes, 4 faults, seeds 1 to 100, wind 2 m/s). 50 cm, airspeed fault, highest speed: mean 1.213, largest 1.393 against 1.35, seeds 25 and 46 fail, seed 11 gives 1.2870. The other 700 flights: 0 failures. All exact.
           Rescues: I ran 400 (seeds 1 to 100), not 800: height lost 1.76 to 3.23 m, 0 failures. E's upper figure of 3.64 m comes from seeds I did not run; consistent, not reproduced.
Reality:   not a physics claim.
Material:  touches D9 for one case of eight: the 50 cm airspeed fault fails 2% of seeds, and its tested seed sits at 1.287 of a 1.35 limit. D7 is safe by a factor of four. With claim 2, which flight "seed 11" is depends on the compiler.
Harm:      cost only. The 800 flights took 3 min 45 s on one core against 22 s for the whole test, and a multi-seed check needs its limit restated as a share or a percentile.
Evidence:  /work/realism-review/V3/c10_seeds broken 1 100 (c10_broken_summary.out):
             a50  airspeed   n=100 highest speed: mean 1.213 max 1.393 | lowest speed: min 0.779 | failures 2 [(25, 4), (46, 4)]  | seed 11: lowest 0.9716 highest 1.2870
             a50  GNSS ... failures 0 ; a50 barometer ... failures 0 ; a50 compass ... failures 0 ; es (all four) ... failures 0
           c10_rescues.tsv: 400 flights, height lost min 1.76 max 3.23 mean 2.51; largest bank 31.1 to 34.7; failures 0
```

```
Claim:     11 (E7, F7) quick checks by reading
Verdict:   confirmed, both
Code:      E7 yes. simulator/src/main.cpp run(): "const double seconds = std::min(0.05, ...)" with the comment "After a hitch the simulation pauses instead of jumping ahead." The panel prints simulated time and no frame rate.
           F7 yes. Searching sim/src, simulator/src and flight/src for fopen, ifstream, fread and the like finds one hit, CreateFileW with GENERIC_WRITE in renderer.cpp, which saves a picture. Both parameter sets are functions in aircraft.c; Flight picks one of two by enum. sim/src/glide.c prints a fixed-control trajectory as CSV but reads nothing.
Number:    10 frames per second is 0.1 s per frame, capped at 0.05: half speed. Own arithmetic.
Reality:   E7 matters only on a slow PC; the cap is deliberate and the gap is that the screen does not say so. F7 holds, with one softening: Flight has accessors and aircraft_step() takes any configuration and controls, so an open-loop replay is a short new program. My own probes are that. Replaying a closed-loop flight, or loading measured parameters, needs a change to the code.
Material:  E7 touches D13 only. F7 touches all of them, since it is the missing route to validation.
Harm:      E7: removing the cap brings back the jump the comment guards against; an on-screen warning has no such cost. F7: none.
Evidence:  grep -rn "fopen\|FILE \*\|fprintf\|ofstream\|ifstream\|fread\|fwrite\|argv" over sim/src, simulator/src, flight/src and the include directories, glide.c aside: one line, simulator/src/main.cpp:450, an fprintf to stderr. A wider search that includes the Windows calls adds renderer.cpp:598, CreateFileW(... GENERIC_WRITE ...).
```

---

## Closing list

Could not break (own probe or own derivation, numbers as claimed):
- Claim 1. Sharper than claimed: 0.001 deg of bank or 0.1 m/s of wind is enough. But the low-wind part is made by the 3 deg stall blend and the verdict by the 2 m/s rule (a 0.2 m drop); both are model choices without data.
- Claim 2. 4.28 m and 83.5 m reproduced; argument order shown to be the sole cause between g++ and clang++.
- Claim 3. +35% reproduced through the full chain. Simulator-only; no document asks for a transmitter mix.
- Claim 4. By arithmetic only.
- Claim 7. Table exact; spread within sampling error.
- Claim 8. All roots and bank angles reproduced on the stock library.
- Claim 10. Fault figures exact.
- Claim 11. Both.

Corrected:
- Claim 5: "the tests accept airspeeds below stall" should read "the speed floors lie below the stall speed and could not detect it"; no nominal flight goes there (lowest 0.835 of cruise in the stock test; 0.78 for 0.06 s in 2 of 160 further flights). The 2 m/s floor (0.73) is also below stall. 24% becomes 23.3% on my draws: unchanged.
- Claim 6: EasyStar 96.7% pass becomes 90 to 97% (90.0% on my 60 draws; pooled 95%). World 51% and 60% become 51 to 63% and 60 to 73%. "Gust intensity is the constant that breaks bands": for the 50 cm glider add the barometer bound, 19 of 49 failing rows. "Every autopilot_test check" is 64 checks from 8 flights, of 691 in the test. Headline moves with range bounds: C_Lmax lower bound down by 0.10 gives about 80% pass with 12% lost (50 cm) and 81% (EasyStar); gust upper bound 1.25 or 2.5 gives 70 or 40% (50 cm).
- Claim 9: 9% becomes 5.3% on my 150 draws (8% pooled); 18% becomes 15.3%.
- Claim 2, side number: contraction 8.5 cm becomes 2.3 cm in my build. Immaterial either way.
- Claim 8, side numbers: level spiral root +0.135 becomes +0.128 /s; B's +0.095 and +0.246 become +0.086 and +0.232 /s.

Refuted: none.

Could not check, and why:
- Claim 2 on MSVC, and the 1 cm maths-library figure: no Windows compiler and no second libm here.
- Claim 4 on screen: the viewer needs Windows and Direct3D 12.
- Claim 10, rescue maximum of 3.64 m: I ran seeds 1 to 100 only (3.23 m).
- Every "reality" figure about real wings, real turbulence and real barometers is from memory or my own calculation from a remembered formula; no source was opened. That applies above all to the C_Lmax lower bound in claim 6, on which the largest movement of the headline rests.
- The Ranger 600's real dihedral, tail volumes and inertia (claim 8) are not in the repository.

One overrun to report: my 800-flight run for claim 10 took 3 min 45 s, above the three-minute guideline.
