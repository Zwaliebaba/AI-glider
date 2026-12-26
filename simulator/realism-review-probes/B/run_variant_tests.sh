#!/bin/bash
# Runs the repository's own tests against aircraft_var.c with knobs set through the environment.
# usage: run_variant_tests.sh "<ENV assignments>" [auto]   (auto: also the 30 s autopilot_test)
cd "$(dirname "$0")"
echo "######## knobs: $1"
echo "--- aircraft_test: failing lines"
env $1 ./var_aircraft_test | grep -E "FAIL|failure"
echo "--- flight_test: failing lines"
env $1 ./var_flight_test | grep -E "^[A-Z5]|FAIL|failure|distance|mean sink|worst bank" 
if [ "$2" = "auto" ]; then
  echo "--- autopilot_test: failing lines"
  env $1 ./var_autopilot_test -v | grep -E "^[A-Z5]|FAIL|failure|height lost|largest bank after|rescue from"
fi
