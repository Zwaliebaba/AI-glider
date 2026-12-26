#!/bin/sh
# Review D: third chain, after the second.
cd /work/realism-review/D
while [ ! -f chain2.done ]; do sleep 5; done
./probe_speedpower > out_speedpower.txt 2>&1
echo done > chain3.done
