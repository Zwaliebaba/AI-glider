#!/bin/sh
# Usage: ./build.sh <probe.c> [extra gcc flags]   (builds ./<probe> against the textual copy)
R=/work/AI-glider
src="$1"; shift
gcc -std=c17 -O2 -Wno-unused-function -I"$R/sim/include" -I. "$src" "$@" -lm -o "${src%.c}"
