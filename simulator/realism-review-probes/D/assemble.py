# Review D: puts report.md together from the hand-written parts and the output files.
import os

D = "/work/realism-review/D"

def read(name):
    with open(os.path.join(D, name)) as f:
        return f.read()

probes = [
    ("Identity of the patched copies", "probe_identity.cpp, build_identity.sh",
     "Builds the same program against the simulator's library and against the patched copies, flies six flights with a circle, a GNSS fault and a radio loss, prints the state every 0.2 s with 17 digits, and compares.",
     "./build_identity.sh > out_identity.txt", ["out_identity.txt"]),
    ("The harness against the repository's test", "probe_harness_check.cpp",
     "The first flight of `autopilot_test -v` (50 cm glider, no wind, seed 1) and the same flight through `harness.h`: the five estimate errors agree to the last printed digit.",
     "/work/realism-review/build/simulator/autopilot_test -v | sed -n 1,26p > out_autopilot_test_v.txt; ./build3.sh probe_harness_check && ./probe_harness_check > out_harness_check.txt",
     ["out_autopilot_test_v.txt", "out_harness_check.txt"]),
    ("Baseline", "probe_baseline.cpp",
     "The test's 15 flights per airframe with nothing injected. Columns as explained in `harness.h` (`line`).",
     "./build.sh probe_baseline && ./probe_baseline > out_baseline.txt", ["out_baseline.txt"]),
    ("Airspeed: scale and faults", "probe_airspeed.cpp",
     "Part 1: the tube reads a share of speed too high or too low. Part 2: faults on the test's own flight (seed 11, 2 m/s).",
     "./build.sh probe_airspeed && ./probe_airspeed 1 > out_airspeed1.txt && ./probe_airspeed 2 > out_airspeed2.txt", ["out_airspeed1.txt", "out_airspeed2.txt"]),
    ("Airspeed: what the scale costs in speed and power", "probe_speedpower.cpp", "Level flight for 120 s, seed 1.",
     "./build2.sh probe_speedpower && ./probe_speedpower > out_speedpower.txt", ["out_speedpower.txt"]),
    ("Airspeed: more reading with more throttle", "probe_static.cpp", "Part 1: the 15 flights. Part 2: the autopilot's climb.",
     "./build3.sh probe_static && ./probe_static 2 > out_static2.txt && ./probe_static 1 > out_static1.txt", ["out_static2.txt", "out_static1.txt"]),
    ("Airspeed: PX4's correction for the SDP3x, evaluated", "px4_sdp3x.py (reads nothing; constants copied from sources/px4_airspeed.cpp)", "",
     "python3 -I px4_sdp3x.py > out_px4_sdp3x.txt", ["out_px4_sdp3x.txt"]),
    ("Faults over 20 flights", "probe_faults.cpp", "Columns: flights that miss a band of the test / are on the ground / reached the supervisor's fallback; flights in which the estimator stopped trusting a sensor (and the earliest time) and in which it never did; lowest true speed as a share of cruise and flights below 0.8; largest bank and flights beyond 45 degrees; largest height range and attitude error.",
     "./build3.sh probe_faults && ./probe_faults 1 > out_faults1.txt && ./probe_faults 2 > out_faults2.txt", ["out_faults1.txt", "out_faults2.txt"]),
    ("Timing in the simulator", "probe_timing.cpp", "A step on the stick, and a step in the gyro reading, at every phase of the frame clocks.",
     "./build.sh probe_timing && ./probe_timing > out_timing.txt", ["out_timing.txt"]),
    ("Servo chain", "probe_servo.cpp", "Parts 1 and 2: pure delay. 3: pulse period and other lags. 4: rate limit and dead band. 5: play. 6: a likely chain.",
     "./build.sh probe_servo && for p in 1 2 3 4 5 6; do ./probe_servo $p > out_servo$p.txt; done", ["out_servo1.txt", "out_servo2.txt", "out_servo3.txt", "out_servo4.txt", "out_servo5.txt", "out_servo6.txt"]),
    ("Delay margin of the 50 cm glider, and the rescue under errors", "probe_delay50.cpp", "",
     "./build2.sh probe_delay50 && ./probe_delay50 1 > out_delay50_1.txt && ./probe_delay50 2 > out_delay50_2.txt", ["out_delay50_1.txt", "out_delay50_2.txt"]),
    ("Frequency of the roll oscillation", "probe_rollmode.cpp", "",
     "./build2.sh probe_rollmode && ./probe_rollmode > out_rollmode.txt", ["out_rollmode.txt"]),
    ("Fallback against the rudder and elevator that really stand there", "probe_fallback.cpp", "The flight of `flight_test.cpp` (`radio_loss_glides_down_in_a_turn`). `out_fallback.txt` is the first run, without the count per wind; the numbers are the same.",
     "./build2.sh probe_fallback && ./probe_fallback > out_fallback2.txt", ["out_fallback2.txt"]),
    ("Surfaces that stand off by a fixed angle, under the autopilot", "probe_trim.cpp", "The line for 3 degrees of aileron is not a result: the scripted hand climb of the harness uses no aileron and does not reach 30 m.",
     "./build3.sh probe_trim && ./probe_trim 1 > out_trim1.txt && ./probe_trim 2 > out_trim2.txt", ["out_trim1.txt", "out_trim2.txt"]),
    ("GNSS", "probe_gnss.cpp", "Part 1: delay. Part 2: receiver filter and noise. Part 3: faults on the test's flight, level and in the circle. In the circle the bank band of the level test (15 degrees) is missed by construction.",
     "./build.sh probe_gnss && for p in 1 2 3; do ./probe_gnss $p > out_gnss$p.txt; done", ["out_gnss1.txt", "out_gnss2.txt", "out_gnss3.txt"]),
    ("Barometer", "probe_baro.cpp", "Part 1: static error with airspeed. Part 2: with throttle, and noise. Part 3: faults.",
     "./build.sh probe_baro && for p in 1 2 3; do ./probe_baro $p > out_baro$p.txt; done", ["out_baro1.txt", "out_baro2.txt", "out_baro3.txt"]),
    ("Inertial sensor", "probe_imu.cpp", "Part 1: lever arm and mounting. Part 2: scale, drift, lost samples. Part 3: vibration. Part 4: faults and the rescue. The line with a 4 g range shows 1e9 where a flight ended early.",
     "./build.sh probe_imu && for p in 1 2 3 4; do ./probe_imu $p > out_imu$p.txt; done", ["out_imu1.txt", "out_imu2.txt", "out_imu3.txt", "out_imu4.txt"]),
    ("Compass", "probe_compass.cpp", "Part 1: fixed offset and soft iron. Part 2: field of the motor current. Part 3: faults.",
     "./build.sh probe_compass && for p in 1 2 3; do ./probe_compass $p > out_compass$p.txt; done", ["out_compass1.txt", "out_compass2.txt", "out_compass3.txt"]),
    ("Motor and battery", "probe_drive.cpp", "Part 1: the autopilot with a slower, weaker or curved drive. The line 'the same with thrust x 0.65' for the 50 cm glider is not a result for the autopilot: the scripted hand climb at three-quarter throttle does not reach 30 m in 5 of 15 flights. Part 2: climb and power.",
     "./build.sh probe_drive && ./probe_drive 1 > out_drive1.txt && ./probe_drive 2 > out_drive2.txt", ["out_drive1.txt", "out_drive2.txt"]),
    ("Radio", "probe_radio.cpp", "A scripted pilot climbs at 0.6 throttle and never lowers the throttle, so after a fallback the motor stays locked and the glider comes down: that is the supervisor's rule. Random loss applies from the start, which is why the 90 % line never arms.",
     "./build.sh probe_radio && ./probe_radio > out_radio.txt", ["out_radio.txt"]),
    ("Hand before the throw", "probe_hand.cpp", "Part 1: gyro offset and attitude error after the throw. Part 2: the 15 flights.",
     "./build2.sh probe_hand && ./probe_hand 1 > out_hand1.txt && ./probe_hand 2 > out_hand2.txt", ["out_hand1.txt", "out_hand2.txt"]),
    ("Touchdown", "probe_touchdown.cpp", "The radio-loss flight of the test to the ground, then what the estimator believes.",
     "./build.sh probe_touchdown && ./probe_touchdown > out_touchdown.txt", ["out_touchdown.txt"]),
    ("Undriven propeller", "probe_prop.c", "The flight model alone, glide with the motor off, drag area of the body raised by a share of the propeller disc.",
     "gcc -O2 -I/work/AI-glider/sim/include probe_prop.c /work/realism-review/build/sim/libglider_sim.a -lm -o probe_prop && ./probe_prop > out_prop.txt", ["out_prop.txt"]),
    ("All terms at once", "probe_combined.cpp", "Sizes in the source (`install`). Then one group left out at a time.",
     "./build2.sh probe_combined && for p in 1 2 3; do ./probe_combined $p > out_combined$p.txt; done", ["out_combined1.txt", "out_combined2.txt", "out_combined3.txt"]),
    ("Hand calculations", "calc_notes.py", "Items 11 and 14 evaluate the EasyStar at 10.5 m/s, not at the controller's cruise of 8.4 m/s; no finding uses those EasyStar lines.", "python3 -I calc_notes.py > out_calc.txt", ["out_calc.txt"]),
]

out = [read("report_main.md").rstrip(), "", read("tables.md").rstrip(), "", "## 6. Probes", ""]
out.append("Everything is in `/work/realism-review/D/`. Nothing was written into the repository or into the shared build folder; the probes link against the libraries there (`sim/libglider_sim.a`, `supervisor/libsupervisor_logic.a`, `flight/libflight_software.a`, and for the identity check `simulator/libglider_flight.a`).")
out.append("")
out.append("- `orig/`: untouched copies of `simulator/src/flight.cpp`, `flight.h`, `sensors.cpp`, `sensors.h`.")
out.append("- `src/`: the patched copies and `inject.h`, the list of switchable terms. Every addition is marked \"review D\"; `diff -u orig/sensors.cpp src/sensors.cpp` and `diff -u orig/flight.cpp src/flight.cpp` show them. A second random generator serves the added terms, so the original random sequence is untouched.")
out.append("- `harness.h`: the flights and bands of `autopilot_test` (`holds`, `broken_sensor`, `rescues`), with more measured. With nothing injected it gives the numbers of `autopilot_test -v` (checked below).")
out.append("- `build.sh`, `build2.sh`, `build3.sh`: compile the patched copies with the library's flags (`g++ -std=c++20 -O3 -DNDEBUG`) and link one probe. The three differ only in which state of the patched copies they hold (2 added the hand and the propeller, 3 the throttle term of the airspeed reading); each state was checked to be identical to the library with nothing injected. Any probe can be rebuilt with `build3.sh`.")
out.append("- `run_chain1.sh` to `run_chain7.sh`: ran the probes one after the other on one core.")
out.append("- `sources/`: files fetched from GitHub and only read: PX4-Autopilot `src/lib/airspeed/airspeed.cpp`, `src/drivers/differential_pressure/sdp3x/SDP3X.hpp`, parameter files of `ekf2`; ArduPilot `libraries/AP_GPS/AP_GPS_UBLOX.cpp`, `libraries/SITL/SITL.cpp`, `libraries/AP_Airspeed/`; ardupilot_wiki `common-measuring-vibration.rst`.")
out.append("- Not opened: any datasheet. `content.u-blox.com` and `sensirion.com` answered 403 through the proxy, once each.")
out.append("")
out.append("Reading the sweep lines: `fail` = flights that miss at least one band of the test, out of those flown; `tiltL`, `tiltC` = largest attitude error in level flight and in the circle, degrees; `yawL`, `yawC` = largest heading error; `hErr`, `vErr` = largest error of estimated height (m) and airspeed (m/s); `windL`, `windC` = largest error of the wind estimate (m/s); `vLow`, `vMean` = true airspeed in level flight as a share of cruise; `hLow`, `hHigh` = true height against the target (m); `bankL` = largest bank in level flight; `qSD`, `elevSD` = spread of pitch rate (deg/s) and elevator (deg); then each missed band as name=value[low,high].")
out.append("")
for title, source, note, command, files in probes:
    out.append(f"### {title}")
    out.append("")
    out.append(f"Source: `{source}`. {note}".rstrip())
    out.append("")
    out.append("```")
    out.append(command)
    out.append("```")
    out.append("")
    for name in files:
        text = read(name).rstrip("\n")
        lines = [l for l in text.split("\n") if not l.startswith(("real\t", "user\t", "sys\t", "[exited"))]
        while lines and not lines[-1].strip():
            lines.pop()
        out.append(f"`{name}`")
        out.append("")
        out.append("```")
        out.extend(lines)
        out.append("```")
        out.append("")
with open(os.path.join(D, "report.md"), "w") as f:
    f.write("\n".join(out) + "\n")
print(len(out), "lines")
