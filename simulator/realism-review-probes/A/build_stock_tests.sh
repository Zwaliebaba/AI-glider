#!/bin/sh
# Builds the three stock tests of the repository against the patched model aircraft_var.c
# (switches read from KN_* environment variables at start; none set = model as it stands).
R=/work/AI-glider
B=/work/realism-review/build
set -e
gcc -std=c17 -O2 -Wno-unused-function -I$R/sim/include -I. -c aircraft_var.c -o aircraft_var.o
gcc -std=c17 -O2 -I$R/sim/include $R/sim/tests/aircraft_test.c aircraft_var.o -lm -o var_aircraft_test
for t in flight_test autopilot_test; do
  g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include \
    $R/simulator/tests/$t.cpp $B/simulator/libglider_flight.a aircraft_var.o \
    $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm -o var_$t
done
