#!/usr/bin/env python3
"""Claim 5: throttle for level flight at cruise speed under the code's law and the propeller law, own trim."""
import math
import numpy as np
from v1lib import *
import q02_bankloop as q
for name, V in (('50', 6.4), ('es', 8.4)):
    a, x, c, elev, thr = q.level_trim(name, V)
    cfg = a.config
    T = cfg.static_thrust * thr * (1 - V / cfg.zero_thrust_speed)
    r = V / cfg.zero_thrust_speed
    xprop = (r + math.sqrt(r * r + 4 * T / cfg.static_thrust)) / 2
    a2, x2, c2, elev2, thr2 = q.level_trim(name, V, V_PROP=1)
    set_variant()
    for t in (0.1,):
        code = cfg.static_thrust * t * (1 - r); prop = cfg.static_thrust * t * (t - r)
    print(f"{name}: level at {V} m/s: code throttle {thr:.3f} (thrust {T:.3f} N); propeller law analytic {xprop:.3f}, trimmed with V_PROP=1 {thr2:.3f};"
          f" at 10% throttle: code {code:+.3f} N, propeller law {prop:+.3f} N (drag in level flight {T:.3f} N);"
          f" thrust per unit throttle at trim: code {cfg.static_thrust*(1-r):.2f} N, propeller law {cfg.static_thrust*(2*xprop-r):.2f} N")
