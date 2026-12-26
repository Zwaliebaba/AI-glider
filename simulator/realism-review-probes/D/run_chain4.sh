#!/bin/sh
# Review D: fourth chain, after the third. The fallback again, now with the count per wind.
cd /work/realism-review/D
while [ ! -f chain3.done ]; do sleep 5; done
./probe_fallback > out_fallback2.txt 2>&1
echo done > chain4.done
