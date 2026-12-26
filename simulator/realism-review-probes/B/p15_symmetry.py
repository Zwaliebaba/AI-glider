# Lead 5: can anything break the exact symmetry? Exactly symmetric start, calm air, elevator ramp into the stall.
# Reports when the bank first leaves zero, its growth rate, the time from crossing CLmax to 30 deg of bank,
# and whether the side of the wing drop depends on tiny changes (1e-12 rad of bank, step size, library build).
import math, sys, ctypes, numpy as np
from glib import *
from simrun import *

def run(m, de_hold, bank0=0.0, rate=5.0, dt=0.001, T=8.0):
    x0 = m.trim_straight(guess=[6.0 if m.which == 0 else 8.0, 0.3, -0.1])
    x = x0.copy(); x[6] = bank0
    sched = lambda t: (math.radians(min(de_hold, rate * t)), 0, 0, 0)
    rows = fly(m, x, sched, T, dt=dt, height=300.0, log_every=1)
    cfg = m.cfg; a = 2 * math.pi / (1 + 2 / (cfg["span"] / cfg["chord"]))
    a_stall = cfg["max_lift"] / a + math.radians(-4) - cfg["wing_incidence"]       # body alpha at which the wing reaches CLmax
    t_stall = first_time(rows, lambda r: r["alpha"] > a_stall)
    t_first = first_time(rows, lambda r: abs(r["roll"]) > 0)
    t_1e6 = first_time(rows, lambda r: abs(r["roll"]) > 1e-6)
    t_1 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(1))
    t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
    side = None
    if t30 is not None:
        side = "right" if next(r for r in rows if r["t"] >= t30)["roll"] > 0 else "left"
    # growth rate between 1e-9 and 1e-3 rad
    ta = first_time(rows, lambda r: abs(r["roll"]) > 1e-9); tb = first_time(rows, lambda r: abs(r["roll"]) > 1e-3)
    growth = math.log(1e6) / (tb - ta) if ta is not None and tb is not None and tb > ta else float("nan")
    pk = max(abs(math.degrees(r["rates"][0])) for r in rows if t30 is None or r["t"] <= t30 + 0.3)
    return dict(t_stall=t_stall, t_first=t_first, t_1e6=t_1e6, t_1=t_1, t30=t30, side=side, growth=growth, peak_p=pk)

f = lambda v: "none" if v is None else f"{v:.3f}"
for which in (0, 1):
    m = Model(which)
    print(f"\n===== {m.name}: elevator ramps at 5 deg/s to 8 deg, calm, exactly symmetric start")
    r = run(m, 8.0)
    print(f"  wing reaches CLmax at t={f(r['t_stall'])} s; bank first non-zero at t={f(r['t_first'])} s; |bank|>1e-6 rad at {f(r['t_1e6'])} s; >1 deg at {f(r['t_1'])} s; >30 deg at {f(r['t30'])} s ({r['side']})")
    print(f"  growth rate of the bank between 1e-9 and 1e-3 rad: {r['growth']:.1f} 1/s; from CLmax to 30 deg of bank: {r['t30'] - r['t_stall']:.3f} s; peak roll rate up to then {r['peak_p']:.0f} deg/s")
    print("  side of the wing drop against tiny changes:")
    for label, kw in (("initial bank +1e-12 rad", dict(bank0=1e-12)), ("initial bank -1e-12 rad", dict(bank0=-1e-12)),
                      ("step 0.5 ms", dict(dt=0.0005)), ("step 2 ms", dict(dt=0.002)), ("elevator to 8.001 deg", dict()), ("ramp 4.99 deg/s", dict(rate=4.99))):
        de = 8.001 if "8.001" in label else 8.0
        r2 = run(m, de, **kw)
        print(f"     {label:26s}: >30 deg at {f(r2['t30'])} s, {r2['side']}")
    print("  with a 0.5 deg initial bank: ", end="")
    r3 = run(m, 8.0, bank0=math.radians(0.5))
    print(f"CLmax at {f(r3['t_stall'])} s, 30 deg at {f(r3['t30'])} s ({r3['side']}): {r3['t30'] - r3['t_stall']:.3f} s after CLmax; peak roll rate {r3['peak_p']:.0f} deg/s")
    mv = Variant(which, knobs=dict(blend_deg=12, post_floor=0.9))
    r4 = run(mv, 8.0, bank0=math.radians(0.5), T=15)
    print(f"  same with the softer lift curve (blend 12 deg, floor 0.9): CLmax at {f(r4['t_stall'])} s, 30 deg at {f(r4['t30'])} s"
          + (f": {r4['t30'] - r4['t_stall']:.3f} s after CLmax; peak roll rate {r4['peak_p']:.0f} deg/s" if r4['t30'] else ""))
    r5 = run(mv, 8.0, T=15)
    print(f"  softer lift curve, exactly symmetric: bank first non-zero at {f(r5['t_first'])} s, >30 deg at {f(r5['t30'])} s ({r5['side']})")

# unstalled flight keeps the symmetry exactly?
m = Model(0)
x0 = m.trim_straight(guess=[6.0, 0.3, -0.1])
rows = fly(m, x0, lambda t: (math.radians(1.0 * math.sin(2 * t)), 0, 0.5, 0), 60.0, height=300.0, log_every=100)
print(f"\n50cm, 60 s of unstalled flight with elevator +-1 deg and half throttle: largest |bank| = {max(abs(r['roll']) for r in rows):.3e} rad, largest |v| = {max(abs(r['vb'][1]) for r in rows):.3e} m/s")
