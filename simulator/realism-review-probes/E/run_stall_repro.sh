#!/bin/sh
# Usage: sh run_stall_repro.sh /work/AI-glider
# Builds the unmodified sim/src/aircraft.c with several compilers and options and runs stall_repro.
here=$(cd "$(dirname "$0")" && pwd); repo=$1
build() { name=$1; shift; "$@" -Isim/include "$here/stall_repro.c" sim/src/aircraft.c -lm -o "$here/stall_repro_$name" && echo "== $name: $*" && "$here/stall_repro_$name"; }
cd "$repo"
build gcc_O3 gcc -std=c17 -O3
build gcc_O0 gcc -std=c17 -O0
build gcc_O3_fma gcc -std=c17 -O3 -mfma -ffp-contract=fast
build clang_O3 clang -std=c17 -O3
build clang_O3_fma clang -std=c17 -O3 -mfma
