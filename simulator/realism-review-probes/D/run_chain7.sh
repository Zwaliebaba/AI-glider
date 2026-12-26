#!/bin/sh
# Review D: seventh chain, after the sixth.
cd /work/realism-review/D
while [ ! -f chain6.done ]; do sleep 5; done
./probe_trim 1 > out_trim1.txt 2>&1
./probe_trim 2 > out_trim2.txt 2>&1
echo done > chain7.done
