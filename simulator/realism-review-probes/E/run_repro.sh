#!/bin/sh
# Usage: sh run_repro.sh /work/AI-glider [extra include dir with patched flight/sensors sources]
# Builds aircraft.c, the supervisor, the flight software, flight.cpp and sensors.cpp from source in
# several configurations, runs repro, and compares every output with the first (gcc -O3, the CI setting on Linux).
here=$(cd "$(dirname "$0")" && pwd); repo=$1; fixed=$2
out="$here/repro_out${fixed:+_fixed}"; mkdir -p "$out"
cd "$repo"
INC="-Isimulator/src -Isim/include -Isupervisor/include -Iflight/include"
CPPSRC="simulator/src/flight.cpp simulator/src/sensors.cpp"
if [ -n "$fixed" ]; then INC="-I$fixed $INC"; CPPSRC="$fixed/flight.cpp $fixed/sensors.cpp"; fi
build() {  # name, C compiler, C++ compiler, common flags, C++-only flags, link flags
  name=$1; cc=$2; cxx=$3; flags=$4; cxxflags=$5; link=$6
  dir="$out/$name"; mkdir -p "$dir"
  for f in sim/src/aircraft.c supervisor/src/crsf.c supervisor/src/supervisor.c flight/src/autopilot.c flight/src/control.c flight/src/estimator.c; do
    $cc -std=c17 $flags $INC -c "$f" -o "$dir/$(basename "$f").o" || exit 1
  done
  [ "$name" = gcc_O3_ulp ] && { $cc -std=c17 -O2 -c "$here/ulp.c" -o "$dir/ulp.o" || exit 1; }
  $cxx -std=c++20 $flags $cxxflags $INC "$here/repro.cpp" $CPPSRC "$dir"/*.o $link -lm -o "$dir/repro" || exit 1
  "$dir/repro" > "$dir/out.txt"
}
build gcc_O3        gcc   g++     "-O3" "" ""
build gcc_O0        gcc   g++     "-O0" "" ""
build gcc_O3_fma    gcc   g++     "-O3 -mfma -ffp-contract=fast" "" ""
build gcc_O3_ulp    gcc   g++     "-O3" "" "-Wl,--wrap=sin,--wrap=cos,--wrap=asin,--wrap=acos,--wrap=log,--wrap=exp,--wrap=atan2,--wrap=sinf,--wrap=cosf,--wrap=tanf,--wrap=asinf,--wrap=atan2f"
build clang_O3      clang clang++ "-O3" "" ""
build clang_O3_fma  clang clang++ "-O3 -mfma" "" ""
build clang_libcxx  clang clang++ "-O3" "-stdlib=libc++" ""
python3 "$here/repro_compare.py" "$out"
