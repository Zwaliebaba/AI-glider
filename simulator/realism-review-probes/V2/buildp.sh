#!/bin/bash
# usage: buildp.sh probe.cpp -> builds ./probe against verifier 2's patched copies of flight.cpp and sensors.cpp
W=/work/realism-review
R=/work/AI-glider
V=$W/V2
INC="-I$V/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
LIBS="$W/build/sim/libglider_sim.a $W/build/supervisor/libsupervisor_logic.a $W/build/flight/libflight_software.a -lm"
[ $V/obj/flight.o -nt $V/src/flight.cpp ] && [ $V/obj/flight.o -nt $V/src/hooks.h ] && [ $V/obj/flight.o -nt $V/src/flight.h ] || { mkdir -p $V/obj; g++ -std=c++20 -O2 $INC -c $V/src/flight.cpp -o $V/obj/flight.o || exit 1; }
[ $V/obj/sensors.o -nt $V/src/sensors.cpp ] && [ $V/obj/sensors.o -nt $V/src/hooks.h ] && [ $V/obj/sensors.o -nt $V/src/sensors.h ] || { g++ -std=c++20 -O2 $INC -c $V/src/sensors.cpp -o $V/obj/sensors.o || exit 1; }
[ $V/obj/aircraft_v2.o -nt $V/src/aircraft_v2.c ] || { gcc -std=c17 -O2 $INC -c $V/src/aircraft_v2.c -o $V/obj/aircraft_v2.o || exit 1; }
src=$1; out=${2:-${src%.cpp}}
g++ -std=c++20 -O2 $INC $src $V/obj/flight.o $V/obj/sensors.o $V/obj/aircraft_v2.o $LIBS -o $out
