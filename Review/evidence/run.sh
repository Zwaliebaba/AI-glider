#!/bin/sh
# Run from the evidence folder with an absolute path to the snapshot as argument.
set -eu
src="$1"
for scenario in scenarios ap reset transcript; do
  gcc -std=c17 -Wall -Wextra -I"$src/supervisor/include" -I"$src/supervisor/tests" \
      "$scenario.c" "$src"/supervisor/src/*.c -o "$scenario"
  ./"$scenario"
done
