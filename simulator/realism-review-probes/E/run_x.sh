#!/bin/sh
# Builds the probes that use the instrumented copy x/ (make_flight_x.py) or the fixed copy.
# Usage: sh run_x.sh /work/AI-glider /tmp/.../scratchpad
here=$(cd "$(dirname "$0")" && pwd); repo=$1; work=$2
cd "$repo"
INC="-I$here/x -Isim/include -Isupervisor/include -Iflight/include"
LIBS="$work/build/sim/libglider_sim.a $work/build/supervisor/libsupervisor_logic.a $work/build/flight/libflight_software.a"
g++ -std=c++20 -O2 $INC "$here/sched.cpp" "$here/x/flight.cpp" "$here/x/sensors.cpp" $LIBS -lm -o "$here/sched" || exit 1
g++ -std=c++20 -O2 -DFLIGHT_X $INC "$here/seeds.cpp" "$here/x/flight.cpp" "$here/x/sensors.cpp" $LIBS -lm -o "$here/seeds_x" || exit 1
