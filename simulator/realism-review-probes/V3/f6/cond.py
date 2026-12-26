#!/usr/bin/env python3
"""Verifier 3: verdict per row of a closed-loop result file (own re-implementation of the rule), and
the pass share as a function of one drawn parameter.  cond.py <results.csv> <samples.csv> <param> [edges...]"""
import csv, sys, collections
HARD = {"still flying", "circles", "keeps flying", "takes over in a steep turn", "lands softly", "and lands", "and survives",
        "autopilot flies", "autopilot keeps control", "hands-off throw lands softly", "comes down", "stick back climbs",
        "pilot takes over", "motor off", "supervisor falls back", "without speed it gives up",
        "airspeed tube recognised as failed", "a stick gives the pilot control", "motor stays off on the ground"}
def verdicts(path, only_autopilot=True):
    v = collections.OrderedDict(); failed = collections.defaultdict(list)
    for r in csv.DictReader(open(path)):
        l = r["label"]; v.setdefault(l, "pass")
        if only_autopilot and r["scenario"].startswith(("throw", "climb", "fallback")): continue
        name = r["name"].strip()
        if r["ok"] == "1" or r["kind"] == "info" or name == "rudder, deg": continue
        failed[l].append((r["scenario"], name, r["value"]))
        kind = "hard" if (r["kind"] == "setup" or name in HARD) else "band"
        if kind == "hard" or v[l] == "pass": v[l] = kind
    return v, failed
if __name__ == "__main__":
    res, smp, param = sys.argv[1:4]
    edges = [float(x) for x in sys.argv[4:] if x != "-v"]
    v, failed = verdicts(res)
    s = {r["label"]: r for r in csv.DictReader(open(smp))}
    labels = [l for l in v if l != "nominal"]
    n = len(labels); c = collections.Counter(v[l] for l in labels)
    print(f"{res.split('/')[-1]}: {n} rows; autopilot_test scenarios: pass {100*c['pass']/n:.1f}%  band {100*c['band']/n:.1f}%  flight lost {100*c['hard']/n:.1f}%")
    x = {l: float(s[l][param]) for l in labels}
    lo = [-1e9] + edges; hi = edges + [1e9]
    for a, b in zip(lo, hi):
        sel = [l for l in labels if a <= x[l] < b]
        if not sel: continue
        cc = collections.Counter(v[l] for l in sel)
        print(f"   {param} in [{a:g}, {b:g}): {len(sel):3d} rows  pass {100*cc['pass']/len(sel):5.1f}%  band {100*cc['band']/len(sel):5.1f}%  lost {100*cc['hard']/len(sel):5.1f}%")
    if "-v" in sys.argv:
        for l in labels:
            if v[l] != "pass": print("  ", l, v[l], f"{param}={x[l]:.3f}", failed[l][:3])
