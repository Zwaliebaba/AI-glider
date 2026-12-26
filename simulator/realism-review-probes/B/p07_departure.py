# Departure 2: stall in a turn, crossed controls, spin search and hands-off recovery. Motor off, calm, servo lag 0.04 s.
import math, sys, numpy as np
from glib import *
from simrun import *

def phase(rows, t0, t1):
    seg = [r for r in rows if t0 <= r["t"] <= t1]
    d = lambda f: (min(f(r) for r in seg), max(f(r) for r in seg))
    al = d(lambda r: math.degrees(r["alpha"])); bk = d(lambda r: math.degrees(r["roll"]))
    V = d(lambda r: r["V"]); sk = d(lambda r: r["vel"][2]); rr = d(lambda r: math.degrees(r["rates"][2]))
    pp = d(lambda r: math.degrees(r["rates"][0])); pt = d(lambda r: math.degrees(r["pitch"])); be = d(lambda r: math.degrees(r["beta"]))
    return (f"body alpha {al[0]:6.1f}..{al[1]:5.1f}  beta {be[0]:6.1f}..{be[1]:5.1f}  bank {bk[0]:7.1f}..{bk[1]:6.1f}  pitch {pt[0]:6.1f}..{pt[1]:5.1f}  "
            f"V {V[0]:5.2f}..{V[1]:5.2f}  sink {sk[0]:6.2f}..{sk[1]:5.2f}  p {pp[0]:6.0f}..{pp[1]:5.0f}  r {rr[0]:6.0f}..{rr[1]:5.0f} deg/s")

def recovery(rows, t_release, vtrim):
    """time and height from release until the glider is within 15 deg of level, sink below 1.5x trim sink for 2 s"""
    h0 = min(rows, key=lambda r: abs(r["t"] - t_release))["h"]
    ok_since = None
    for r in rows:
        if r["t"] < t_release: continue
        good = abs(r["roll"]) < math.radians(15) and abs(r["V"] - vtrim) < 0.2 * vtrim and abs(r["rates"][1]) < 0.35
        if good:
            ok_since = r["t"] if ok_since is None else ok_since
            if r["t"] - ok_since >= 2.0:
                lo = min(q["h"] for q in rows if q["t"] >= t_release)
                return ok_since - t_release, h0 - lo
        else:
            ok_since = None
    return None, h0 - min(q["h"] for q in rows if q["t"] >= t_release)

def scenario(m, x0, name, pro, t_hold, T=30.0, verbose=False):
    """pro(t) -> controls during the pro-departure phase; at t_hold all controls go to neutral."""
    vtrim = math.hypot(x0[0], x0[2])
    sched = lambda t: pro(t) if t < t_hold else (0, 0, 0, 0)
    rows = fly(m, x0, sched, T, servo_lag=0.04, height=500.0)
    print(f"  {name}")
    print(f"     last 3 s of held controls: {phase(rows, t_hold - 3, t_hold)}")
    hl = 500 - min(rows, key=lambda r: abs(r['t'] - t_hold))['h']
    tr, dh = recovery(rows, t_hold, vtrim)
    print(f"     height lost while held ({t_hold:.0f} s): {hl:.1f} m; hands-off recovery: "
          + (f"level and near trim speed after {tr:.1f} s, lowest point {dh:.1f} m below release" if tr is not None else f"NOT recovered in {T - t_hold:.0f} s ({dh:.1f} m lost)"))
    if verbose: show(rows, every=0.5)
    return rows

D = math.radians
for which in (0, 1):
    m = Model(which)
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    print(f"\n===== {m.name}")
    ramp = lambda t, v, rate=10.0, t0=0.0: D(max(0.0, min(v, rate * (t - t0))))
    if which == 0:
        scenario(m, x0, "A  full up elevator (25) + full rudder (25) from glide, held 10 s", lambda t: (D(25), D(25), 0, 0), 10)
        scenario(m, x0, "B  up elevator 10 + full rudder 25, held 10 s", lambda t: (D(10), D(25), 0, 0), 10)
        scenario(m, x0, "C  turn on 2 deg rudder for 8 s, then elevator ramps to 8 deg (10 deg/s), held to 16 s", lambda t: (ramp(t, 8, 10, 8.0), D(2), 0, 0), 16)
        scenario(m, x0, "D  turn on 2 deg rudder for 8 s, then elevator ramps to 25 deg, held to 16 s", lambda t: (ramp(t, 25, 10, 8.0), D(2), 0, 0), 16)
        scenario(m, x0, "E  full rudder 25 alone, held 5 s (the README's spiral dive)", lambda t: (0, D(25), 0, 0), 5)
        scenario(m, x0, "F  rudder 5 alone, held 20 s (aircraft_test's 'steep' case)", lambda t: (0, D(5), 0, 0), 20, T=45)
        scenario(m, x0, "G  up elevator 8 alone, held 10 s (stall and wing drop by round-off)", lambda t: (D(8), 0, 0, 0), 10)
        scenario(m, x0, "H  up elevator 16 alone, held 10 s", lambda t: (D(16), 0, 0, 0), 10)
    else:
        scenario(m, x0, "A  classic spin entry: elevator ramps to 25, at 2 s full right rudder, held to 12 s", lambda t: (ramp(t, 25, 12.5), D(25) if t > 2 else 0, 0, 0), 12)
        scenario(m, x0, "B  crossed: full up elevator, full right rudder, full LEFT aileron, held 10 s", lambda t: (D(25), D(25), 0, D(-25)), 10)
        scenario(m, x0, "C  pro-spin aileron: full up elevator, full right rudder, full right aileron, held 10 s", lambda t: (D(25), D(25), 0, D(25)), 10)
        scenario(m, x0, "D  30 deg banked turn (aileron 5 for 2 s) then elevator ramps to 10, held to 12 s", lambda t: (ramp(t, 10, 10, 2.0), 0, 0, D(5) if t < 2 else 0), 12)
        scenario(m, x0, "E  skidded turn: rudder 15 right + aileron 5 left held, elevator ramps to 8 from 3 s, held to 13 s", lambda t: (ramp(t, 8, 10, 3.0), D(15), 0, D(-5)), 13)
        scenario(m, x0, "F  full aileron 25 alone held 3 s", lambda t: (0, 0, 0, D(25)), 3)
        scenario(m, x0, "G  up elevator 8 alone, held 10 s", lambda t: (D(8), 0, 0, 0), 10)
        scenario(m, x0, "H  up elevator 25 alone, held 10 s", lambda t: (D(25), 0, 0, 0), 10)
if len(sys.argv) > 1:
    pass
