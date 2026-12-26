#!/usr/bin/env python3
"""Verifier 3: own draws in the uncertainty specialist's sample format.
  gen_samples.py <a50|es> <count> <seed> <out.csv> [name=low:high ...]   (overrides of F's ranges, model parameters)
Uses F's parameter table (params.py, imported read-only) but its own random seed, so the rows differ from F's."""
import random, sys, pathlib, csv
sys.dont_write_bytecode = True
sys.path.insert(0, '/work/realism-review/F')
import params as P
airframe, count, seed, out = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
base, rng = P.nominal(airframe), list(P.ranges(airframe))
for o in sys.argv[5:]:
    name, r = o.split('=')
    lo, hi = map(float, r.split(':'))
    rng[P.NAMES.index(name)] = (lo, hi)
    print('override', name, lo, hi)
random.seed(f'V3-{seed}-{airframe}')
rows, labels = [list(base)], ['nominal']
for n in range(1, count + 1):
    row = [random.uniform(*r) if r else b for b, r in zip(base, rng)]
    P.fix_izz(row, base)
    rows.append(row); labels.append(f'v{n}')
with open(out, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['label'] + P.NAMES)
    for l, r in zip(labels, rows): w.writerow([l] + [f'{v:.10g}' for v in r])
print('wrote', count, 'rows to', out)
