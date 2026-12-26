#!/bin/bash
cd /work/realism-review/V3/f6
while pgrep -f "chain.sh" > /dev/null; do sleep 5; done
t() { local t0=$SECONDS; "$@"; echo "$* : $((SECONDS - t0)) s"; }
t ./cl a50 w_a50_base.csv cl_w_a50_base.csv 0 30 world
t ./cl a50 w_a50_tau.csv cl_w_a50_tau.csv 0 30 world
t ./cl es w_es_base.csv cl_w_es_base.csv 0 30 world
t ./cl es w_es_tau.csv cl_w_es_tau.csv 0 30 world
echo chain2 done
