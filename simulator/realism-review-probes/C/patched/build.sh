#!/bin/sh
# Builds a probe against the patched copies of flight.cpp and aircraft.c.
# usage: build.sh probe.cpp output
set -e
W=/work/realism-review
R=/work/AI-glider
P=$W/C/patched
mkdir -p $P/obj
if [ ! -f $P/obj/aircraft_patched.o ] || [ $P/aircraft_patched.c -nt $P/obj/aircraft_patched.o ] || [ $P/wind_field.h -nt $P/obj/aircraft_patched.o ]; then
  gcc -std=c17 -O3 -DNDEBUG -I$P -I$R/sim/include -c $P/aircraft_patched.c -o $P/obj/aircraft_patched.o
fi
if [ ! -f $P/obj/flight_patched.o ] || [ $P/flight_patched.cpp -nt $P/obj/flight_patched.o ] || [ $P/flight.h -nt $P/obj/flight_patched.o ] || [ $P/wind_field.h -nt $P/obj/flight_patched.o ]; then
  g++ -std=c++20 -O3 -DNDEBUG -I$P -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include -c $P/flight_patched.cpp -o $P/obj/flight_patched.o
fi
g++ -std=c++20 -O3 -DNDEBUG -I$P -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include "$1" \
  $P/obj/flight_patched.o $P/obj/aircraft_patched.o \
  $W/build/simulator/libglider_flight.a $W/build/sim/libglider_sim.a \
  $W/build/supervisor/libsupervisor_logic.a $W/build/flight/libflight_software.a -lm -o "$2"
