#!/bin/sh
# Review D: builds one probe against the patched copies. Usage: ./build.sh probe_name
R=/work/AI-glider
B=/work/realism-review/build
D=/work/realism-review/D
INC="-I$D/src -I$D -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
LIBS="$B/sim/libglider_sim.a $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm"
[ -f $D/sensors.o ] || g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/sensors.cpp -o $D/sensors.o || exit 1
[ -f $D/flight.o ] || g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/flight.cpp -o $D/flight.o || exit 1
g++ -std=c++20 -O2 -Wall -Wextra $INC $D/$1.cpp $D/flight.o $D/sensors.o $LIBS -o $D/$1
