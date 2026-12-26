#!/usr/bin/env python3
"""Verifier 3: own draws of the world and sensor constants in F's sample format (airframe nominal).
  gen_world.py <a50|es> <count> <seed> <out.csv> [name=low:high ...]"""
import random, sys, csv
sys.dont_write_bytecode = True
sys.path.insert(0, '/work/realism-review/F')
import params as P
airframe, count, seed, out = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
base = P.nominal(airframe)
world = {w[0]: w[2] for w in P.WORLD}
for o in sys.argv[5:]:
    name, r = o.split('='); lo, hi = map(float, r.split(':')); world[name] = (lo, hi); print('override', name, lo, hi)
random.seed(f'V3-world-{seed}')
first = len(P.MODEL)
rows, labels = [list(base)], ['nominal']
for n in range(1, count + 1):
    row = list(base)
    for j, w in enumerate(P.WORLD):
        v = random.uniform(*world[w[0]])
        row[first + j] = round(v) if w[0] == 'gnss_delay_ms' else v
    rows.append(row); labels.append(f'vw{n}')
with open(out, 'w', newline='') as f:
    wr = csv.writer(f); wr.writerow(['label'] + P.NAMES)
    for l, r in zip(labels, rows): wr.writerow([l] + [f'{v:.10g}' for v in r])
print('wrote', count, 'rows to', out)
