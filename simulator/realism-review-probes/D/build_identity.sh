#!/bin/sh
# Review D: the identity check. Builds probe_identity.cpp once against the simulator's own library
# and headers, once against the patched copies, runs both and compares the output byte for byte.
R=/work/AI-glider
B=/work/realism-review/build
D=/work/realism-review/D
LIBS="$B/sim/libglider_sim.a $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm"
g++ -std=c++20 -O2 -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include \
    $D/probe_identity.cpp $B/simulator/libglider_flight.a $LIBS -o $D/identity_lib || exit 1
g++ -std=c++20 -O2 -I$D/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include \
    $D/probe_identity.cpp $D/flight3.o $D/sensors3.o $LIBS -o $D/identity_patched3 || exit 1
$D/identity_lib > $D/identity_lib.txt
$D/identity_patched3 > $D/identity_patched3.txt
cmp $D/identity_lib.txt $D/identity_patched3.txt && echo IDENTICAL
wc -l $D/identity_lib.txt
md5sum $D/identity_lib.txt $D/identity_patched3.txt
