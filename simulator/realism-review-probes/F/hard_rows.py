#!/usr/bin/env python3
"""hard_rows.py <cl results.csv> <ol results.csv>: rows of the closed-loop Monte Carlo that lose the flight in a
scenario taken from autopilot_test, with their open-loop stall margin, and the pass share against that margin."""
import csv, sys, collections
import numpy as np
sys.path.insert(0, ".")
from analyze_cl import HARD
cl = list(csv.DictReader(open(sys.argv[1])))
ol = {r["label"]: r for r in csv.DictReader(open(sys.argv[2]))}
auto = lambda s: not s.startswith(("throw", "climb", "fallback"))
bad = collections.defaultdict(list)
anyfail = collections.defaultdict(bool)
labels = list(dict.fromkeys(r["label"] for r in cl))
for r in cl:
    if r["ok"] == "0" and auto(r["scenario"]) and r["name"].strip() != "rudder, deg":
        anyfail[r["label"]] = True
        if r["kind"] == "setup" or r["name"].strip() in HARD:
            bad[r["label"]].append(f'{r["scenario"]}:{r["name"].strip()}')
key = "cruise_over_stall"
print(f"rows that lose the flight or never reach the starting condition (autopilot_test scenarios): {len(bad)} of {len(labels) - 1}")
for l, v in bad.items():
    o = ol[l]
    print(f'  {l:6s} cruise/stall {float(o[key]):.3f}  stall {float(o["stall_speed"]):.2f} m/s  static margin {float(o["static_margin"]):.3f}  {sorted(set(v))[:4]}')
x = np.array([float(ol[l][key]) for l in labels[1:]])
f = np.array([anyfail[l] for l in labels[1:]])
for lo, hi in ((0, 1.15), (1.15, 1.2), (1.2, 1.3), (1.3, 9)):
    m = (x >= lo) & (x < hi)
    print(f"  cruise/stall in [{lo}, {hi}): {m.sum():3d} rows, every autopilot_test check passes in {100 * (~f[m]).mean() if m.sum() else float('nan'):5.1f}%")
