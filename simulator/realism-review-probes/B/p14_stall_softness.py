# How the departure depends on the two constants of the post-stall lift curve (blend width, and a post-stall floor).
# For each variant: lift curve of the wing section, roll root on the stalled trim branch, and the elevator-hold manoeuvre of p05.
import math, numpy as np
from glib import *
from simrun import *

def lift_curve_note(m, blend, floor):
    cfg = m.cfg; AR = cfg["span"] / cfg["chord"]; a = 2 * math.pi / (1 + 2 / AR); a0 = math.radians(-4)
    cmax = cfg["max_lift"]
    def cl(alpha):
        lin = a * (alpha - a0); plate = max(-0.8, min(0.8, 1.1 * math.sin(2 * alpha)))
        if floor > 0 and abs(alpha) < math.radians(45):
            plate = max(plate, floor * cmax) if lin > 0 else min(plate, -floor * cmax)
        s = max(0.0, min(1.0, (abs(lin) - cmax) / (a * math.radians(blend))))
        return (1 - s) * max(-cmax, min(cmax, lin)) + s * plate
    astall = cmax / a + a0
    pts = [cl(astall + math.radians(d)) for d in (0, 1, 2, 3, 5, 8, 12)]
    slope = (cl(astall + math.radians(1.0)) - cl(astall + math.radians(0.0))) / math.radians(1.0)
    return astall, pts, slope

for which in (0, 1):
    print(f"\n===== {'50cm' if which == 0 else 'EasyStar'}")
    for blend, floor in ((3, 0), (6, 0), (12, 0), (24, 0), (3, 0.8), (12, 0.8), (12, 0.9), (20, 0.9)):
        m = Variant(which, knobs=dict(blend_deg=blend, post_floor=floor))
        astall, pts, slope = lift_curve_note(m, blend, floor)
        x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
        # roll root at the stalled trims: continuation in elevator up to 25 deg, worst lateral root
        x = x0.copy(); worst = (-1e9, 0); lonworst = (-1e9, 0); first_unstable = None
        for de in np.arange(0.0, 25.01, 0.5):
            xn = m.trim_straight(elevator=math.radians(de), guess=[x[0], x[2], x[7]])
            if xn is None: continue
            x = xn
            A = m.jacobian(x, (math.radians(de), 0, 0, 0))
            lat = max(np.linalg.eigvals(A[np.ix_(LAT, LAT)]).real); lon = max(np.linalg.eigvals(A[np.ix_(LON, LON)]).real)
            if lat > worst[0]: worst = (lat, de)
            if lon > lonworst[0]: lonworst = (lon, de)
            if first_unstable is None and lat > 0.05: first_unstable = de
        print(f"  blend {blend:2d} deg, floor {floor:.1f}: section CL at stall+0,1,2,3,5,8,12 deg = " + " ".join(f"{p:.2f}" for p in pts) +
              f"; slope just past the stall {slope:+.1f}/rad")
        print(f"       stalled trims: laterally unstable from elevator {first_unstable} deg; worst lateral root {worst[0]:+.1f}/s (at {worst[1]:.1f} deg), worst longitudinal root {lonworst[0]:+.2f}/s")
        for de_hold in (5, 12, 25):
            sched = lambda t: (math.radians(min(de_hold, 5.0 * t)), 0, 0, 0)
            xi = x0.copy(); xi[6] = math.radians(0.5)
            rows = fly(m, xi, sched, 20.0, height=300.0)
            t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
            last = [r for r in rows if r["t"] > 15]
            bank = (min(math.degrees(r["roll"]) for r in last), max(math.degrees(r["roll"]) for r in last))
            print(f"       elevator to {de_hold:2d} deg (5 deg/s) with 0.5 deg initial bank: |bank|>30 deg at t={('%.2f s' % t30) if t30 is not None else 'never'}; "
                  f"last 5 s: bank {bank[0]:.0f}..{bank[1]:.0f} deg, V {np.mean([r['V'] for r in last]):.2f}, sink {np.mean([r['vel'][2] for r in last]):.2f} m/s; height lost in 20 s {300 - rows[-1]['h']:.0f} m")
