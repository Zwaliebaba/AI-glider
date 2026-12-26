#!/bin/sh
# Review D: fifth chain, after the fourth.
cd /work/realism-review/D
while [ ! -f chain4.done ]; do sleep 5; done
./probe_static 2 > out_static2.txt 2>&1
./probe_static 1 > out_static1.txt 2>&1
echo done > chain5.done
