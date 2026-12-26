# D14: does the fallback conclusion transfer from the 50 cm polyhedral model to an aileron aircraft with little dihedral
# (the Ranger 600 is the aileron "Stunt" version; its dihedral is not known)? Same model, dihedral varied.
import math, numpy as np
from glib import *
from simrun import *
for inner, outer in ((4, 16), (4, 8), (3, 3), (1.5, 1.5), (0, 0)):
    m = Model(0, inner_dihedral=math.radians(inner), outer_dihedral=math.radians(outer))
    x0 = m.trim_straight(guess=[6.0, 0.3, -0.1])
    A = m.jacobian(x0, (0, 0, 0, 0))
    lam = np.linalg.eigvals(A[np.ix_(LAT, LAT)])
    real = sorted([z.real for z in lam if abs(z.imag) < 1e-9], key=abs)
    sp = real[0] if real else float("nan")
    out = []
    for rud in (0.55, 1.0):
        rows = fly(m, x0, lambda t: (0, math.radians(rud), 0, 0), 60.0, height=3000, log_every=200)
        e = rows[-1]; at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
        out.append(f"rudder {rud} deg: bank at 10/30/60 s {math.degrees(at(10)['roll']):.0f}/{math.degrees(at(30)['roll']):.0f}/{math.degrees(e['roll']):.0f} deg, sink at 60 s {e['vel'][2]:.2f} m/s, V {e['V']:.1f}")
    print(f"dihedral {inner}/{outer} deg: spiral root {sp:+.3f}/s ({'time constant %.1f s' % (-1/sp) if sp < 0 else 'doubles in %.1f s' % (math.log(2)/sp)}); " + "; ".join(out))
# EasyStar aileron response with the lifting-line factor
for kappa in (1.0, 0.69):
    v = Variant(1, knobs=dict(anti=kappa))
    x0 = v.trim_straight(guess=[8.0, 0.3, -0.1])
    for da in (5, 10):
        rows = fly(v, x0, lambda t: (0, 0, 0, math.radians(da)), 4.0, servo_lag=0.04, height=300, log_every=10)
        t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
        at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
        print(f"EasyStar, antisymmetric factor {kappa}: aileron {da} deg: roll rate at 0.3 s {math.degrees(at(0.3)['rates'][0]):.1f} deg/s, 30 deg of bank at {t30:.2f} s")
