# Checks the time-domain downwash lag of aircraft_var.c against the linear prediction of p11 (elevator step, no servo lag).
import math, numpy as np
from glib import *
from simrun import *
for which in (0, 1):
    for lag in (0.0, 1.0):
        m = Variant(which, knobs=dict(downwash_lag=lag))
        x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
        rows = fly(m, x0, lambda t: (math.radians(0.5), 0, 0, 0), 0.6, log_every=1, height=100)
        a0 = rows[0]["alpha"]
        al = np.array([r["alpha"] - a0 for r in rows]); t = np.array([r["t"] for r in rows]); q = np.array([r["rates"][1] for r in rows])
        # the short-period response of alpha has settled before the phugoid moves much: take the value at 0.35 s as the plateau
        plateau = al[int(0.35 / 0.001)]
        t63 = t[np.argmax(al >= 0.632 * plateau)]; t90 = t[np.argmax(al >= 0.9 * plateau)]
        print(f"{m.name}, downwash lag {'on ' if lag else 'off'}: alpha step response to 0.5 deg elevator: 63% at {t63*1000:.0f} ms, 90% at {t90*1000:.0f} ms; "
              f"peak q {math.degrees(q.max()):.2f} deg/s at {t[q.argmax()]*1000:.0f} ms; q at 0.3 s {math.degrees(q[300]):.2f} deg/s")
