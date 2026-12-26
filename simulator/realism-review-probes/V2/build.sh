#!/bin/bash
# usage: build.sh probe.cpp  -> builds ./probe against the unmodified prebuilt libraries
W=/work/realism-review
R=/work/AI-glider
src=$1; out=${src%.cpp}
g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include $src \
  $W/build/simulator/libglider_flight.a $W/build/sim/libglider_sim.a \
  $W/build/supervisor/libsupervisor_logic.a $W/build/flight/libflight_software.a -lm -o $out
