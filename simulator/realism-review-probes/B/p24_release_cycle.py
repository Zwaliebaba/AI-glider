# EasyStar: full aileron for 3 s, then hands off for 60 s. Does it settle? Stock stall model against the softer one.
import math, numpy as np
from glib import *
from simrun import *
for label, knobs in (("stock stall model", {}), ("softer stall (blend 12 deg, floor 0.9)", dict(blend_deg=12.0, post_floor=0.9))):
    for which in (1, 0):
        v = Variant(which, knobs=knobs)
        x0 = v.trim_straight(guess=[8.0 if which else 6.0, 0.3, -0.1])
        sched = (lambda t: (0, 0, 0, math.radians(25) if t < 3 else 0)) if which else (lambda t: (0, math.radians(25) if t < 3 else 0, 0, 0))
        rows = fly(v, x0, sched, 63.0, servo_lag=0.04, height=1000.0, log_every=20)
        out = []
        for a, b in ((13, 23), (43, 63)):
            seg = [r for r in rows if a <= r["t"] <= b]
            out.append(f"{a}-{b} s: V {min(r['V'] for r in seg):.1f}..{max(r['V'] for r in seg):.1f} m/s, |bank| up to {max(abs(math.degrees(r['roll'])) for r in seg):.0f} deg, "
                       f"mean sink {(seg[0]['h']-seg[-1]['h'])/(seg[-1]['t']-seg[0]['t']):.2f} m/s")
        # dominant period of the airspeed in the last 20 s
        seg = [r for r in rows if r["t"] >= 43]; vs = np.array([r["V"] for r in seg]); ts = np.array([r["t"] for r in seg])
        up = [ts[i] for i in range(1, len(vs)) if vs[i - 1] < vs.mean() <= vs[i]]
        per = np.mean(np.diff(up)) if len(up) > 2 else float("nan")
        print(f"{v.name:9s} {label}: full {'aileron' if which else 'rudder'} 3 s then hands off; " + "; ".join(out) + f"; airspeed cycle period {per:.1f} s")
