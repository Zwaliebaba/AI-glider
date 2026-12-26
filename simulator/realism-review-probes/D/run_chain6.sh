#!/bin/sh
# Review D: sixth chain, after the fifth.
cd /work/realism-review/D
while [ ! -f chain5.done ]; do sleep 5; done
./probe_faults 1 > out_faults1.txt 2>&1
./probe_faults 2 > out_faults2.txt 2>&1
echo done > chain6.done
