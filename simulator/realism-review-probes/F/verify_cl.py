#!/usr/bin/env python3
"""Checks that cl in mode "full" reproduces every number of the repository's autopilot_test -v and flight_test."""
import csv, re
test = []
for line in open("verify_autopilot_lib.out"):
    m = re.match(r"\s+(ok|FAIL)\s+(.*?)\s+(-?\d+\.\d+)\s+\[", line)
    if m: test.append((m.group(2).strip(), float(m.group(3))))
mine = []
for a in ("a50", "es"):
    rows = [r for r in csv.DictReader(open(f"cl_full_{a}.csv")) if r["kind"] == "check" and not r["scenario"].startswith(("throw", "climb", "fallback", "long"))]
    mine += [(r["name"].strip(), float(r["value"])) for r in rows]
rows = [r for r in csv.DictReader(open("cl_full_es.csv")) if r["kind"] == "check" and r["scenario"] == "long_flight"]
mine += [(r["name"].strip(), float(r["value"])) for r in rows]
print(len(test), "checks in autopilot_test -v;", len(mine), "in the probe")
bad = [(i, t, m) for i, (t, m) in enumerate(zip(test, mine)) if t[0] != m[0] or abs(t[1] - m[1]) > 6e-4 * max(1, abs(t[1]))]
print("differences beyond the test's three printed decimals:", len(bad), bad[:5])
for a in ("a50", "es"):
    rows = [r for r in csv.DictReader(open(f"cl_full_{a}.csv"))]
    print(a, "failed checks:", [(r["scenario"], r["name"], r["value"]) for r in rows if r["ok"] == "0"])
    print("   flight_test scenarios:", [(r["scenario"], r["name"].strip(), r["value"]) for r in rows if r["scenario"].startswith(("throw", "climb", "fallback")) and r["kind"] == "check"])
