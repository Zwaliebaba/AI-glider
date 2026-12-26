#!/bin/sh
# Builds a probe against the UNPATCHED prebuilt libraries (the command given in shared.md).
# usage: build_unpatched.sh probe.cpp output
set -e
W=/work/realism-review
cd /work/AI-glider
g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include "$1" \
  "$W/build/simulator/libglider_flight.a" "$W/build/sim/libglider_sim.a" \
  "$W/build/supervisor/libsupervisor_logic.a" "$W/build/flight/libflight_software.a" -lm -o "$2"
