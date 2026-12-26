#!/bin/sh
# Usage: ./run_variant.sh <label> KN_X=.. KN_Y=..   Runs the three stock tests against the patched
# model with these switches and keeps the output in variant_<label>.out
label="$1"; shift
out="variant_$label.out"
{
  echo "### switches: $*"
  echo "## aircraft_test"; env "$@" ./var_aircraft_test
  echo "## flight_test"; env "$@" ./var_flight_test
  echo "## autopilot_test -v (failures only shown below; full log in $out.full)"
  env "$@" ./var_autopilot_test -v > "$out.full" 2>&1
  grep -B40 FAIL "$out.full" | grep -E "FAIL|wind|^50 cm|^EasyStar|rescue|fault|radio|refuses|disarmed|eleven" 
  tail -1 "$out.full"
} > "$out" 2>&1
grep -E "FAIL|failure" "$out"
