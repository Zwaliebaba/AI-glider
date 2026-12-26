#!/bin/bash
# Runs the closed-loop probe in pieces that each stay under three minutes on one core, and joins them.
#   run_cl.sh <mode> <airframe> <samples.csv> <outname> <first> <last> <rows per piece>
set -e
cd "$(dirname "$0")"
mode=$1 a=$2 samples=$3 name=$4 first=$5 last=$6 piece=$7
part=0
rm -f $name.part*.csv
while [ $first -le $last ]; do
    end=$((first + piece - 1)); [ $end -gt $last ] && end=$last
    t0=$SECONDS
    ./cl $a $samples $name.part$part.csv $first $end $mode
    echo "$name $mode $first..$end: $((SECONDS - t0)) s wall"
    first=$((end + 1)); part=$((part + 1))
done
head -1 $name.part0.csv > $name.csv
for f in $(ls $name.part*.csv | sort -V); do tail -n +2 $f >> $name.csv; done
rm -f $name.part*.csv
