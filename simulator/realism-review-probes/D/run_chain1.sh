#!/bin/sh
# Review D: runs the sensor probes one after the other (one core).
cd /work/realism-review/D
while pgrep -x probe_servo > /dev/null; do sleep 3; done
./probe_fallback > out_fallback.txt 2>&1
for p in 1 2 3; do ./probe_gnss $p > out_gnss$p.txt 2>&1; done
for p in 1 2 3; do ./probe_baro $p > out_baro$p.txt 2>&1; done
for p in 1 2 3 4; do ./probe_imu $p > out_imu$p.txt 2>&1; done
for p in 1 2 3; do ./probe_compass $p > out_compass$p.txt 2>&1; done
for p in 1 2; do ./probe_drive $p > out_drive$p.txt 2>&1; done
./probe_radio > out_radio.txt 2>&1
echo done > chain1.done
