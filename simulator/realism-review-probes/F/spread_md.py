#!/usr/bin/env python3
"""spread_md.py: joins the two spread tables of analyze_ol.py (analyze_ol_a50.out, analyze_ol_es.out) into markdown."""
def read(path):
    rows = []
    for line in open(path):
        if line.startswith("==="):
            continue
        if line.startswith("observable"):
            continue
        if not line.strip():
            if rows: break
            continue
        parts = [p.strip() for p in line.rstrip("\n").split("|")]
        head = parts[0]
        name, unit, nominal = head[:62].strip(), head[62:70].strip(), head[70:].strip()
        rows.append((name, unit, nominal, parts[1].split(), parts[2].split()))
    return rows
a, e = read("analyze_ol_a50.out"), read("analyze_ol_es.out")
print("| Observable | Unit | 50 cm nominal | 50 cm p5 | p50 | p95 | EasyStar nominal | EasyStar p5 | p50 | p95 |")
print("|---|---|---|---|---|---|---|---|---|---|")
for ra, re_ in zip(a, e):
    assert ra[0] == re_[0]
    print(f"| {ra[0]} | {ra[1]} | {ra[2]} | {' | '.join(ra[3])} | {re_[2]} | {' | '.join(re_[3])} |")
print()
print("| Observable (as drawn, never trimmed) | Unit | 50 cm p5 | p50 | p95 | EasyStar p5 | p50 | p95 |")
print("|---|---|---|---|---|---|---|---|")
keep = ("trim speed, neutral", "sink rate", "glide ratio", "trim speed / stall", "static margin", "bank after 60 s of 1 deg", "airspeed after 60 s of 1 deg", "smallest whole", "full-throttle climb, wings level", "glide speed with 2 deg")
for ra, re_ in zip(a, e):
    if ra[0].startswith(keep):
        print(f"| {ra[0]} | {ra[1]} | {' | '.join(ra[4])} | {' | '.join(re_[4])} |")
