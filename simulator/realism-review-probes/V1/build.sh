#!/bin/sh
# Builds the verifier's variant of the flight model and the three repository tests against it.
set -e
W=/work/realism-review
R=/work/AI-glider
cd $W/V1
gcc -std=c17 -O2 -fPIC -I$R/sim/include -I. -c aircraft_v.c -o aircraft_v.o
gcc -shared -o libv1.so aircraft_v.o -lm
gcc -std=c17 -O2 -I$R/sim/include $R/sim/tests/aircraft_test.c aircraft_v.o -lm -o v_aircraft_test
LIBS="aircraft_v.o $W/build/simulator/libglider_flight.a $W/build/supervisor/libsupervisor_logic.a $W/build/flight/libflight_software.a"
INC="-I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
g++ -std=c++20 -O2 $INC $R/simulator/tests/flight_test.cpp $LIBS -lm -o v_flight_test
g++ -std=c++20 -O2 $INC $R/simulator/tests/autopilot_test.cpp $LIBS -lm -o v_autopilot_test
echo built
