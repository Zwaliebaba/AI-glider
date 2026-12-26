#!/bin/sh
# Runs the seed sweeps one after the other (single-threaded), each chunk under three minutes.
# Usage: sh run_seeds.sh    (after building ./seeds, see make_seeds.sh)
here=$(cd "$(dirname "$0")" && pwd)
cd "$here"
for range in "6 30" "31 55" "56 80" "81 105"; do
  set -- $range
  ./seeds holds $1 $2 > seeds_holds_$1_$2.tsv
done
for range in "1 50" "51 100" "101 150" "151 200"; do
  set -- $range
  ./seeds rescues $1 $2 > seeds_rescues_$1_$2.tsv
done
for range in "1 25" "26 50" "51 75" "76 100"; do
  set -- $range
  ./seeds broken $1 $2 > seeds_broken_$1_$2.tsv
done
for range in "1 25" "26 50" "51 75" "76 100"; do
  set -- $range
  ./seeds radio $1 $2 > seeds_radio_$1_$2.tsv
done
./seeds two 1 100 > seeds_two_1_100.tsv
echo done > seeds_done.flag
