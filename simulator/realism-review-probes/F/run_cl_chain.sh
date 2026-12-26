#!/bin/bash
# Closed-loop studies after the seed study, one piece at a time (each piece under three minutes of CPU).
cd "$(dirname "$0")"
while pgrep -f "run_cl.sh seeds" > /dev/null; do sleep 5; done
while [ ! -f ol_a50_T.samples.csv ]; do sleep 5; done
./run_cl.sh mc a50 ol_a50_T.samples.csv cl_mc_a50 0 150 25
while [ ! -f ol_es_T.samples.csv ]; do sleep 5; done
./run_cl.sh mc es ol_es_T.samples.csv cl_mc_es 0 150 25
./run_cl.sh world a50 world_a50.csv cl_world_a50 0 100 34
./run_cl.sh world es world_es.csv cl_world_es 0 100 34
echo chain done
