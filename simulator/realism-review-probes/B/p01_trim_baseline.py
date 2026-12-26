# Baseline glide trim, cross-check against the repository's own 60 s time integration.
import math, numpy as np
from glib import *
for which in (0, 1):
    m = Model(which)
    x = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    u, w, th = x[0], x[2], x[7]
    V = math.hypot(u, w); alpha = math.atan2(w, u); gamma = th - alpha
    S = m.cfg["span"] * m.cfg["chord"]
    CL = m.cfg["mass"] * G * math.cos(gamma) / (0.5 * RHO * V * V * S)
    print(f"{m.name}: trim V={V:.4f} m/s  alpha_body={math.degrees(alpha):.3f} deg  theta={math.degrees(th):.3f} deg "
          f"gamma={math.degrees(gamma):.3f} deg  sink={-V*math.sin(gamma):.4f} m/s  L/D={-1/math.tan(gamma):.3f}  CL={CL:.4f}")
    # time integration, as aircraft_test does (60 s at 2 ms from level at 6 or 8 m/s)
    m.set_state([6.0 if which == 0 else 8.0, 0, 0, 0, 0, 0, 0, 0])
    m.step((0, 0, 0, 0), n=60000, dt=0.002)
    s = m.state()
    print(f"   after 120 s of RK4: V={s['V']:.4f}  sink={s['vel'][2]:.4f}  pitch={math.degrees(s['pitch']):.3f} deg")
