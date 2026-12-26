#!/bin/sh
# Makes aircraft_x.c: the repository's sim/src/aircraft.c with two changes and nothing else:
#   1. derivative() is no longer static, so a probe can linearise the model;
#   2. one hook call after coefficients(), so a probe can see alpha and Reynolds number of every panel.
# Usage: sh make_aircraft_x.sh /work/AI-glider
set -e
here=$(cd "$(dirname "$0")" && pwd)
sed -e 's/^static Derivative derivative(/void (*probe_hook)(int panel, double alpha, double reynolds, const Section *section);\nDerivative derivative(const Aircraft *aircraft, const AircraftState *s, const Controls *controls, Vec3 wind);\nDerivative derivative(/' \
    -e 's/^        const Coefficients k = coefficients(&p->section, alpha, reynolds);/        const Coefficients k = coefficients(\&p->section, alpha, reynolds);\n        if (probe_hook) probe_hook(i, alpha, reynolds, \&p->section);/' \
    "$1/sim/src/aircraft.c" > "$here/aircraft_x.c"
diff "$1/sim/src/aircraft.c" "$here/aircraft_x.c" || true
