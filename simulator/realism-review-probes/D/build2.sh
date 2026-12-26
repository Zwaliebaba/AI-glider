#!/bin/sh
# Review D: builds one probe against the patched copies (second build of the objects, with the
# hand and propeller terms). Usage: ./build2.sh probe_name
R=/work/AI-glider
B=/work/realism-review/build
D=/work/realism-review/D
INC="-I$D/src -I$D -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
LIBS="$B/sim/libglider_sim.a $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm"
g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/sensors.cpp -o $D/sensors2.o || exit 1
g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra $INC -c $D/src/flight.cpp -o $D/flight2.o || exit 1
g++ -std=c++20 -O2 -Wall -Wextra $INC $D/$1.cpp $D/flight2.o $D/sensors2.o $LIBS -o $D/$1
