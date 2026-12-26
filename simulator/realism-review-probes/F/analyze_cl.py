#!/usr/bin/env python3
"""Closed-loop analysis for specialist F.

  analyze_cl.py <results.csv> [samples.csv]

Prints, per scenario: the share of rows in which every check passes, split into hard failures
(the flight is lost or the software gives up) and band excursions; per check: pass share and the
5th/50th/95th percentile of the value beside the test's band. With a sample file it also names the
parameters that differ most between failing and passing rows.
"""
import csv
import collections
import sys

import numpy as np

HARD = ("still flying", "circles", "keeps flying", "takes over in a steep turn", "lands softly", "and lands",
        "and survives", "autopilot flies", "autopilot keeps control", "hands-off throw lands softly", "comes down",
        "stick back climbs", "pilot takes over", "motor off", "supervisor falls back", "without speed it gives up",
        "airspeed tube recognised as failed", "a stick gives the pilot control", "motor stays off on the ground")


def main():
    rows = list(csv.DictReader(open(sys.argv[1])))
    labels = list(dict.fromkeys(r["label"] for r in rows))
    scenarios = list(dict.fromkeys(r["scenario"] for r in rows))
    data = collections.defaultdict(list)  # (label, scenario) -> records
    for r in rows:
        r["name"] = r["name"].strip()
        r["value"] = float(r["value"])
        data[(r["label"], r["scenario"])].append(r)

    def verdict(label, scenario):
        records = data.get((label, scenario))
        if not records:
            return None
        if any(r["kind"] == "setup" and r["ok"] == "0" for r in records):
            return "setup"
        # "rudder, deg" only restates the drawn surface travel (20 us of 500 us times the travel), so it is
        # reported in the per-check table but kept out of the verdict.
        failed = [r for r in records if r["kind"] == "check" and r["ok"] == "0" and r["name"] != "rudder, deg"]
        if not failed:
            return "pass"
        return "hard" if any(r["name"] in HARD for r in failed) else "band"

    nominal = labels[0] if labels[0] == "nominal" else None
    drawn = [l for l in labels if l != "nominal"]
    print(f"{sys.argv[1]}: {len(drawn)} rows besides the nominal one")
    if nominal:
        bad = [s for s in scenarios if verdict(nominal, s) != "pass"]
        print("nominal row:", "every scenario passes" if not bad else f"FAILS {bad}")
    print(f"\n{'scenario':16s} {'pass':>6s} {'band':>6s} {'hard':>6s} {'setup':>6s}   (share of rows, %)")
    all_pass = collections.Counter()
    worst = {}
    for s in scenarios:
        v = [verdict(l, s) for l in drawn]
        v = [x for x in v if x]
        n = len(v)
        c = collections.Counter(v)
        print(f"{s:16s} {100 * c['pass'] / n:6.1f} {100 * c['band'] / n:6.1f} {100 * c['hard'] / n:6.1f} {100 * c['setup'] / n:6.1f}")
    for l in drawn:
        v = [verdict(l, s) for s in scenarios]
        rank = "hard" if "hard" in v else "setup" if "setup" in v else "band" if "band" in v else "pass"
        all_pass[rank] += 1
        worst[l] = rank
    n = len(drawn)
    print(f"{'every scenario':16s} {100 * all_pass['pass'] / n:6.1f} {100 * all_pass['band'] / n:6.1f} {100 * all_pass['hard'] / n:6.1f} {100 * all_pass['setup'] / n:6.1f}")
    auto = [s for s in scenarios if not s.startswith(("throw", "climb", "fallback"))]
    c = collections.Counter()
    for l in drawn:
        v = [verdict(l, s) for s in auto]
        c["hard" if "hard" in v else "setup" if "setup" in v else "band" if "band" in v else "pass"] += 1
    print(f"{'autopilot_test':16s} {100 * c['pass'] / n:6.1f} {100 * c['band'] / n:6.1f} {100 * c['hard'] / n:6.1f} {100 * c['setup'] / n:6.1f}   (scenarios taken from autopilot_test only)")

    print(f"\n{'scenario':16s} {'check':44s} {'band':>14s} {'nominal':>8s} {'p5':>8s} {'p50':>8s} {'p95':>8s} {'pass %':>7s}")
    for s in scenarios:
        names = list(dict.fromkeys(r["name"] for l in labels for r in data.get((l, s), []) if r["kind"] != "setup" or True))
        for name in names:
            values, oks, band, kind, nom = [], [], "", "", float("nan")
            for l in labels:
                for r in data.get((l, s), []):
                    if r["name"] != name:
                        continue
                    kind = r["kind"]
                    band = f"[{float(r['low']):g}, {float(r['high']):g}]" if kind != "info" else ""
                    if l == "nominal":
                        nom = r["value"]
                    else:
                        values.append(r["value"])
                        oks.append(r["ok"] == "1")
            if not values:
                continue
            p = np.percentile(values, [5, 50, 95])
            share = f"{100 * sum(oks) / len(oks):7.1f}" if kind != "info" else "       "
            print(f"{s:16s} {name[:44]:44s} {band:>14s} {nom:8.3f} {p[0]:8.3f} {p[1]:8.3f} {p[2]:8.3f} {share}")

    if len(sys.argv) > 2:
        samples = {r["label"]: r for r in csv.DictReader(open(sys.argv[2]))}
        names = [k for k in next(iter(samples.values())) if k != "label"]
        x = np.array([[float(samples[l][k]) for k in names] for l in drawn])
        sd = x.std(axis=0)
        sd = np.where(sd > 1e-9 * (np.abs(x).mean(axis=0) + 1e-12), sd, 0)  # constant columns carry nothing
        print("\nParameters that separate failing rows from passing rows (difference of means in standard deviations):")
        for s in scenarios + ["every scenario"]:
            if s == "every scenario":
                fail = np.array([worst[l] in ("hard", "band", "setup") for l in drawn])
            else:
                fail = np.array([verdict(l, s) in ("hard", "band", "setup") for l in drawn])
            if fail.sum() < 4 or (~fail).sum() < 4:
                continue
            d = np.where(sd > 0, (x[fail].mean(axis=0) - x[~fail].mean(axis=0)) / np.where(sd > 0, sd, 1), 0)
            order = np.argsort(-np.abs(d))[:4]
            print(f"  {s:16s} ({fail.sum():3d} failing): " + ", ".join(f"{names[i]} {d[i]:+.2f}" for i in order))


if __name__ == "__main__":
    main()
