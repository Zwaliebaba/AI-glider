#!/bin/sh
# Review D: as build2.sh, into a third pair of objects (inject.h gained pitot_throttle), so that
# probes already built and queued are not touched. Usage: ./build3.sh probe_name
R=/work/AI-glider
B=/work/realism-review/build
D=/work/realism-review/D
INC="-I$D/src -I$D -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
LIBS="$B/sim/libglider_sim.a $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm"
g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/sensors.cpp -o $D/sensors3.o || exit 1
g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/flight.cpp -o $D/flight3.o || exit 1
g++ -std=c++20 -O2 -Wall -Wextra $INC $D/$1.cpp $D/flight3.o $D/sensors3.o $LIBS -o $D/$1
