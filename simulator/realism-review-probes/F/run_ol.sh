#!/bin/bash
# Runs the open-loop probe in row ranges of at most 100 rows (each under three minutes on one core)
# and joins the pieces. U = parameters as drawn; T = tail incidence re-solved for the nominal trim speed.
set -e
cd "$(dirname "$0")"
timed() { local what=$1 t0=$SECONDS; shift; "$@"; echo "$what: $((SECONDS - t0)) s wall"; }
run() {  # airframe samples outname mode
    local a=$1 samples=$2 name=$3 mode=$4 rows first last part
    rows=$(($(wc -l < "$samples") - 1))
    rm -f "$name".part*.csv
    first=0; part=0
    while [ $first -lt $rows ]; do
        last=$((first + 99)); [ $last -ge $rows ] && last=$((rows - 1))
        if [ "$mode" = T ]; then
            timed "$name rows $first..$last" ./ol $a $samples $name.part$part.csv $first $last retrim $name.samples.part$part.csv
        else
            timed "$name rows $first..$last" ./ol $a $samples $name.part$part.csv $first $last
        fi
        first=$((last + 1)); part=$((part + 1))
    done
    head -1 $name.part0.csv > $name.csv
    for f in $(ls $name.part*.csv | sort -V); do tail -n +2 $f >> $name.csv; done
    if [ "$mode" = T ]; then
        head -1 $name.samples.part0.csv > $name.samples.csv
        for f in $(ls $name.samples.part*.csv | sort -V); do tail -n +2 $f >> $name.samples.csv; done
    fi
    rm -f $name.part*.csv $name.samples.part*.csv
}
for a in a50 es; do
    run $a oat_$a.csv ol_${a}_oat_U U
    run $a oat_$a.csv ol_${a}_oat_T T
    run $a samples_$a.csv ol_${a}_T T
    run $a samples_$a.csv ol_${a}_U U
done
echo done
