#!/usr/bin/env python3
"""Condenses verbose autopilot_test logs: for each airframe and check, the worst value over the
runs (largest magnitude relative to the band centre) and the band. Usage: summarize.py a.full b.full"""
import re, sys
def load(path):
    air = None; out = {}
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("50 cm glider"): air = "50cm"; continue
        if line.startswith("EasyStar 3") and "," not in line: air = "EasyStar"; continue
        m = re.match(r"\s+(ok|FAIL)\s+(.*?)\s+(-?\d+\.\d+)\s+\[(.*), (.*)\]", line)
        if not m: continue
        key = (air, m.group(2).strip())
        v = float(m.group(3)); lo = float(m.group(4)); hi = float(m.group(5))
        d = out.setdefault(key, {"min": v, "max": v, "fail": 0, "n": 0, "band": (lo, hi)})
        d["min"] = min(d["min"], v); d["max"] = max(d["max"], v); d["n"] += 1; d["fail"] += m.group(1) == "FAIL"
    return out
logs = [load(p) for p in sys.argv[1:]]
keys = list(logs[0].keys())
print(f"{'airframe':9s} {'check':42s} " + "  ".join(f"{p.split('variant_')[-1].replace('.out.full',''):>24s}" for p in sys.argv[1:]))
for k in keys:
    if "estimate" in k[1] or k[1] in ("autopilot flies", "still flying", "circles", "pilot takes over", "aligns first", "not in the hand", "pilot keeps control"): continue
    row = []
    for lg in logs:
        d = lg.get(k)
        row.append("        -" if d is None else f"{d['min']:8.2f}..{d['max']:8.2f} F{d['fail']}/{d['n']:<2d}")
    print(f"{k[0]:9s} {k[1]:42s} " + "  ".join(f"{r:>24s}" for r in row))
