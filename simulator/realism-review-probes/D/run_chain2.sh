#!/bin/sh
# Review D: second chain, after the first.
cd /work/realism-review/D
while [ ! -f chain1.done ]; do sleep 5; done
./probe_hand 2 > out_hand2.txt 2>&1
./probe_delay50 1 > out_delay50_1.txt 2>&1
./probe_delay50 2 > out_delay50_2.txt 2>&1
for p in 1 2 3; do ./probe_combined $p > out_combined$p.txt 2>&1; done
echo done > chain2.done
