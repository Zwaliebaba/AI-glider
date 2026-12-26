#!/usr/bin/env python3
"""Open-loop analysis for specialist F: modes, spread table, variance ranking, aircraft_test pass shares.

Reads the files written by run_ol.sh and prints everything the report quotes.
  U = parameters as drawn (as built, never trimmed)
  T = the same draws with the tail incidence re-solved so that the neutral glide has the nominal speed
"""
import csv
import math
import sys

import numpy as np

HERE = __file__.rsplit("/", 1)[0]
LN2 = math.log(2)


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return rows


def matrix(row, prefix):
    return np.array([[float(row[f"{prefix}{i}{j}"]) for j in range(8)] for i in range(8)])


def modes(row, prefix):
    """Mode properties from one 8x8 matrix (u, w, q, theta | v, p, r, phi)."""
    m = matrix(row, prefix)
    out = {}
    if not np.isfinite(m).all() or not m.any():
        return out
    out["coupling"] = max(np.abs(m[:4, 4:]).max(), np.abs(m[4:, :4]).max())
    lon = np.linalg.eigvals(m[:4, :4])
    lon = sorted(lon, key=abs)
    slow, fast = lon[:2], lon[2:]
    if abs(slow[0].imag) > 1e-9:
        out["phugoid_period"] = 2 * math.pi / abs(slow[0].imag)
        out["phugoid_damping"] = -slow[0].real / abs(slow[0])
    else:
        out["phugoid_period"] = float("nan")
        out["phugoid_damping"] = float("nan")
    wn = math.sqrt(abs(fast[0] * fast[1]))
    out["short_period_freq"] = wn  # rad/s, natural frequency
    out["short_period_damping"] = -(fast[0] + fast[1]).real / (2 * wn)
    out["lon_max_real"] = max(v.real for v in lon)

    lat = np.linalg.eigvals(m[4:, 4:])
    pairs = [v for v in lat if v.imag > 1e-9]
    reals = sorted(v.real for v in lat if abs(v.imag) <= 1e-9)
    if len(pairs) == 1 and len(reals) == 2:
        d = pairs[0]
        out["dutch_period"] = 2 * math.pi / d.imag
        out["dutch_damping"] = -d.real / abs(d)
        out["roll_tau"] = -1 / reals[0]
        out["spiral_rate"] = reals[1]          # 1/s; positive is divergence
        out["spiral_t2"] = LN2 / reals[1] if reals[1] > 0 else float("inf")
    else:
        out["dutch_period"] = out["dutch_damping"] = out["roll_tau"] = float("nan")
        out["spiral_rate"] = max(v.real for v in lat)
        out["spiral_t2"] = float("nan")
        out["lateral_odd"] = 1
    out["lat_max_real"] = max(v.real for v in lat)
    return out


def enrich(rows):
    for r in rows:
        for prefix, tag in (("A", ""), ("C", "climb_"), ("L", "level_")):
            for k, v in modes(r, prefix).items():
                r[tag + k] = v
        for k in list(r):
            if len(k) == 3 and k[0] in "ACL" and k[1:].isdigit():
                del r[k]
    return rows


def number(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return float("nan")


OBSERVABLES = [
    # key, label, unit, digits
    ("trim_speed", "trim speed, neutral controls", "m/s", 2),
    ("sink", "sink rate in that glide", "m/s", 3),
    ("glide_ratio", "glide ratio", "", 2),
    ("stall_speed", "stall speed (trimmed aircraft C_Lmax)", "m/s", 2),
    ("trim_over_stall", "trim speed / stall speed", "", 3),
    ("cruise_over_stall", "controller cruise speed / stall speed", "", 3),
    ("static_margin", "static margin", "chord", 3),
    ("phugoid_period", "phugoid period", "s", 2),
    ("phugoid_damping", "phugoid damping ratio", "", 3),
    ("short_period_freq", "short-period natural frequency", "rad/s", 1),
    ("short_period_damping", "short-period damping ratio", "", 2),
    ("dutch_period", "Dutch-roll period", "s", 2),
    ("dutch_damping", "Dutch-roll damping ratio", "", 3),
    ("roll_tau", "roll time constant", "s", 3),
    ("spiral_rate", "spiral root, glide (positive diverges)", "1/s", 3),
    ("level_spiral_rate", "spiral root, level cruise", "1/s", 3),
    ("climb_spiral_rate", "spiral root, full-throttle climb", "1/s", 3),
    ("r1_bank60", "bank after 60 s of 1 deg rudder", "deg", 1),
    ("r1_speed60", "airspeed after 60 s of 1 deg rudder", "m/s", 2),
    ("r5_bank60", "bank after 60 s of 5 deg rudder", "deg", 1),
    ("r5_speed60", "airspeed after 60 s of 5 deg rudder", "m/s", 1),
    ("critical_rudder_deg", "smallest whole rudder angle that ends in a spiral dive", "deg", 0),
    ("full_rudder_s_to_45deg", "25 deg rudder: time to 45 deg of bank", "s", 2),
    ("speed_2deg_down", "glide speed with 2 deg of down elevator", "m/s", 2),
    ("speed_10pct_down", "glide speed with 10% of down elevator travel", "m/s", 2),
    ("pitch_acc_per_rad_elevator", "pitch acceleration per rad of elevator", "rad/s2", 0),
    ("yaw_acc_per_rad_rudder", "yaw acceleration per rad of rudder", "rad/s2", 1),
    ("roll_rate_per_aileron", "steady roll rate per aileron angle", "1/s", 2),
    ("climb_rate", "full-throttle climb, wings level", "m/s", 2),
    ("climb_power", "electrical power in that climb", "W", 1),
    ("handsoff_climb_rate", "full throttle hands-off from 1 deg of bank, climb at 30-40 s", "m/s", 2),
    ("handsoff_climb_bank_deg", "  bank at 40 s", "deg", 1),
    ("level_throttle", "throttle for level flight at cruise speed", "", 3),
    ("level_power", "electrical power, level at cruise speed", "W", 2),
    ("endurance_min", "endurance, level at cruise speed, whole battery", "min", 0),
]

# The bands of sim/tests/aircraft_test.c.
TEST_BANDS = {
    "a50": [("t_trim_airspeed", 5.8, 6.5), ("t_glide_ratio", 6.5, 9.3), ("t_bank_after_upset", 0, 1),
            ("t_rudder2_bank5s", 5, 60), ("t_rudder1_bank", 3, 15), ("t_rudder1_airspeed", 5.5, 8),
            ("t_rudder5_airspeed", 12, 30), ("t_elevator2_airspeed", 6.5, 9), ("t_climb_rate", 2.0, 4.0),
            ("t_climb_power", 6.8, 10.2)],
    "es": [("t_trim_airspeed", 7.5, 9), ("t_glide_ratio", 8, 12), ("t_bank_after_upset", 0, 3),
           ("t_rudder1_bank", 3, 20), ("t_aileron5_bank1s", 5, 30), ("t_climb_rate", 2.5, 6),
           ("t_static_power", 130, 175)],
}


def percentiles(values):
    v = np.array([x for x in values if np.isfinite(x)])
    if len(v) == 0:
        return (float("nan"),) * 3, 0
    return tuple(np.percentile(v, [5, 50, 95])), len(v)


def fmt(x, digits):
    if x != x:
        return "n/a"
    if math.isinf(x):
        return "inf"
    return f"{x:.{digits}f}"


def spread_table(airframe):
    print(f"\n=== Spread table, {airframe} ===")
    sets = {tag: enrich(load(f"{HERE}/ol_{airframe}_{tag}.csv")) for tag in ("T", "U")}
    nominal = sets["T"][0]
    print(f"{'observable':62s} {'unit':7s} {'nominal':>8s} | {'T p5':>8s} {'T p50':>8s} {'T p95':>8s} | {'U p5':>8s} {'U p50':>8s} {'U p95':>8s}")
    for key, name, unit, digits in OBSERVABLES:
        line = f"{name:62s} {unit:7s} {fmt(number(nominal, key), digits):>8s} |"
        for tag in ("T", "U"):
            (p5, p50, p95), n = percentiles([number(r, key) for r in sets[tag][1:]])
            line += f" {fmt(p5, digits):>8s} {fmt(p50, digits):>8s} {fmt(p95, digits):>8s} |"
        print(line)
    for tag in ("T", "U"):
        rows = sets[tag][1:]
        n = len(rows)
        share = lambda test: 100.0 * sum(1 for r in rows if test(r)) / n
        print(f"\n  {airframe} {tag}: {n} samples")
        print(f"    glide trim found by Newton:                 {share(lambda r: number(r, 'trim_ok') == 1):5.1f}%")
        print(f"    spiral mode unstable in the glide:          {share(lambda r: number(r, 'spiral_rate') > 0):5.1f}%")
        print(f"    spiral mode unstable in level cruise:       {share(lambda r: number(r, 'level_spiral_rate') > 0):5.1f}%")
        print(f"    spiral mode unstable in full-throttle climb:{share(lambda r: number(r, 'climb_spiral_rate') > 0):5.1f}%")
        print(f"    wings-level full-throttle climb exists:     {share(lambda r: number(r, 'climb_ok') == 1):5.1f}%")
        print(f"    level flight possible at cruise speed:      {share(lambda r: number(r, 'level_ok') == 1):5.1f}%")
        print(f"    1 deg rudder: bank at 60 s within 3..15/20: {share(lambda r: 3 <= number(r, 'r1_bank60') <= (15 if airframe == 'a50' else 20)):5.1f}%")
        print(f"    1 deg rudder already a spiral dive:         {share(lambda r: number(r, 'critical_rudder_deg') <= 1):5.1f}%")
        print(f"    critical rudder <= 2 deg:                   {share(lambda r: number(r, 'critical_rudder_deg') <= 2):5.1f}%")
        print(f"    5 deg rudder is NOT a spiral dive:          {share(lambda r: number(r, 'critical_rudder_deg') > 5):5.1f}%")
        print(f"    cruise speed below 1.2 x stall speed:       {share(lambda r: number(r, 'cruise_over_stall') < 1.2):5.1f}%")
        print(f"    cruise speed below 1.1 x stall speed:       {share(lambda r: number(r, 'cruise_over_stall') < 1.1):5.1f}%")
        hist = {}
        for r in rows:
            c = number(r, "critical_rudder_deg")
            hist[c] = hist.get(c, 0) + 1
        print("    critical rudder histogram (deg: samples):", {int(k): v for k, v in sorted(hist.items())})
        print(f"    aircraft_test bands ({tag}):")
        every = 0
        for r in rows:
            every += all(lo <= number(r, k) <= hi for k, lo, hi in TEST_BANDS[airframe])
        for k, lo, hi in TEST_BANDS[airframe]:
            print(f"      {k:24s} [{lo:g}, {hi:g}]  nominal {number(nominal, k):8.3f}  pass {share(lambda r: lo <= number(r, k) <= hi):5.1f}%")
        print(f"      all checks together: {100.0 * every / n:5.1f}%")
    return sets


def ranking(airframe, sets):
    print(f"\n=== Which parameters carry the variance, {airframe} ===")
    for tag in ("T", "U"):
        oat = enrich(load(f"{HERE}/ol_{airframe}_oat_{tag}.csv"))
        by = {r["label"]: r for r in oat}
        names = sorted({l.split(":")[0] for l in by if ":" in l}, key=lambda n: list(by).index(n + ":lo"))
        samples_path = f"{HERE}/ol_{airframe}_T.samples.csv" if tag == "T" else f"{HERE}/samples_{airframe}.csv"
        samples = load(samples_path)[1:]
        mc = sets[tag][1:]
        # Regressors: every drawn parameter; in T the tail incidence is an outcome, not a draw.
        reg = [n for n in names if not (tag == "T" and n == "tail_incidence_deg")]
        x = np.array([[float(s[n]) for n in reg] for s in samples])
        # Rank regression: robust against the few samples that trim beside the stall.
        ranks = lambda a: np.argsort(np.argsort(a, axis=0), axis=0).astype(float)
        xs = ranks(x)
        xs = (xs - xs.mean(axis=0)) / xs.std(axis=0)
        print(f"\n  {tag}: one-at-a-time swing over the range (first-order variance share), and Monte Carlo regression")
        for key, name, unit, digits in OBSERVABLES:
            swings = []
            for n in names:
                if tag == "T" and n == "tail_incidence_deg":
                    continue  # re-solved in T
                lo, hi = number(by[n + ":lo"], key), number(by[n + ":hi"], key)
                if np.isfinite(lo) and np.isfinite(hi):
                    swings.append((n, (hi - lo) / 2))
            total = sum(s * s for _, s in swings)
            if total <= 0:
                continue
            swings.sort(key=lambda t: -abs(t[1]))
            top = ", ".join(f"{n} {s:+.{max(digits, 2)}f} ({100 * s * s / total:.0f}%)" for n, s in swings[:4])
            sigma = math.sqrt(total / 3)
            y = np.array([number(r, key) for r in mc])
            ok = np.isfinite(y)
            r2 = float("nan")
            if ok.sum() > 60 and y[ok].std() > 0:
                yr = ranks(y[ok])
                yr = (yr - yr.mean()) / yr.std()
                a = np.column_stack([xs[ok], np.ones(ok.sum())])
                beta, *_ = np.linalg.lstsq(a, yr, rcond=None)
                r2 = 1 - ((a @ beta - yr) ** 2).sum() / ok.sum()
                order = np.argsort(-np.abs(beta[:-1]))[:4]
                mc_top = ", ".join(f"{reg[i]} {'+' if beta[i] > 0 else '-'}{beta[i] ** 2 * 100:.0f}%" for i in order)
            else:
                mc_top = "n/a"
            p5, p95 = (np.percentile(y[ok], [5, 95]) if ok.sum() else (float("nan"),) * 2)
            print(f"    {name[:52]:52s} sd(1st order) {sigma:8.3f} | {top}")
            print(f"    {'':52s} MC (p95-p5)/3.29 {(p95 - p5) / 3.29:8.3f}  rank R2 {r2:4.2f} | {mc_top}")


if __name__ == "__main__":
    np.set_printoptions(linewidth=200)
    for airframe in sys.argv[1:] or ["a50", "es"]:
        sets = spread_table(airframe)
        ranking(airframe, sets)
