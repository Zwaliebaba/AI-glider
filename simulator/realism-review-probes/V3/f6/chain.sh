#!/bin/bash
# Verifier 3: closed-loop runs on own draws, one piece after the other (each piece under three minutes, one core).
cd /work/realism-review/V3/f6
t() { local t0=$SECONDS; "$@"; echo "$* : $((SECONDS - t0)) s"; }
t ./cl a50 t_a50_base.csv cl_a50_base_a.csv 0 30 mc
t ./cl es t_es_base.csv cl_es_base_a.csv 0 30 mc
python3 -I gen_samples.py a50 30 lowcl s_a50_lowcl.csv max_lift=0.70:0.80
t ./c_ol a50 s_a50_lowcl.csv o_a50_lowcl.csv t_a50_lowcl.csv
t ./cl a50 t_a50_lowcl.csv cl_a50_lowcl.csv 0 30 mc
python3 -I gen_samples.py es 30 lowcl s_es_lowcl.csv max_lift=0.80:0.90
t ./c_ol es s_es_lowcl.csv o_es_lowcl.csv t_es_lowcl.csv
t ./cl es t_es_lowcl.csv cl_es_lowcl.csv 0 30 mc
t ./cl a50 t_a50_base.csv cl_a50_base_b.csv 31 60 mc
t ./cl es t_es_base.csv cl_es_base_b.csv 31 60 mc
echo chain done
