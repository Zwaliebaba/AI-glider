# Departure 1: straight stall. Elevator ramps from neutral at 5 deg/s to a held value; motor off.
# (a) exactly symmetric; (b) with a 0.5 deg initial bank; reports when |bank| passes 30 deg and what follows.
import math, sys, numpy as np
from glib import *
from simrun import *

def run(m, x0, de_hold, bank0, T=20.0, verbose=False):
    ramp = 5.0
    sched = lambda t: (math.radians(min(de_hold, ramp * t)), 0, 0, 0)
    x = x0.copy(); x[6] = math.radians(bank0)
    rows = fly(m, x, sched, T, height=200.0)
    t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
    t90 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(90))
    last = [r for r in rows if r["t"] > T - 5]
    Vmin = min(r["V"] for r in rows); Vmax = max(r["V"] for r in rows)
    yaw_rate = np.mean([abs(math.degrees(r["rates"][2])) for r in last])
    alpha = np.mean([math.degrees(r["alpha"]) for r in last]) + math.degrees(m.cfg["wing_incidence"])
    bank_rng = (min(math.degrees(r["roll"]) for r in last), max(math.degrees(r["roll"]) for r in last))
    sink = np.mean([r["vel"][2] for r in last]); Vend = np.mean([r["V"] for r in last])
    maxp = max(abs(math.degrees(r["rates"][0])) for r in rows)
    print(f"  elevator {de_hold:5.1f} deg, initial bank {bank0:4.2f} deg: |bank|>30 at t={t30}, >90 at t={t90}; max |p|={maxp:6.0f} deg/s; "
          f"V range {Vmin:.2f}..{Vmax:.2f}; last 5 s: V={Vend:.2f}, sink={sink:.2f}, wing alpha={alpha:.1f} deg, "
          f"bank {bank_rng[0]:.0f}..{bank_rng[1]:.0f} deg, mean |r|={yaw_rate:.0f} deg/s, height lost {200 - rows[-1]['h']:.1f} m")
    if verbose: show(rows, every=0.5)
    return rows

for which in (0, 1):
    m = Model(which)
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    print(f"\n{m.name}: elevator ramp at 5 deg/s from glide trim, then held; 20 s")
    for de in (2, 3, 5, 8, 12, 16, 20, 25):
        run(m, x0, de, 0.0)
    for de in (2, 3, 5, 8, 12, 16, 20, 25):
        run(m, x0, de, 0.5)
if len(sys.argv) > 1:
    m = Model(int(sys.argv[1]))
    x0 = m.trim_straight(guess=[6.0 if m.which == 0 else 8.0, 0.3, -0.1])
    run(m, x0, float(sys.argv[2]), float(sys.argv[3]), verbose=True)
