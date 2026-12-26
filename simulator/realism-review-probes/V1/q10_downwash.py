#!/usr/bin/env python3
"""Claim 6 and F9: effect of a weaker downwash on trim speed, tail incidence, static margin and the
speed change per elevator; and the tail-size sweep with fixed and with re-solved tail incidence."""
import math
import numpy as np
from v1lib import *

def glide(name, elev=0.0, v0=None, **over):
    a = make(name, **over)
    x = trim_straight(a, ctl(elevator_deg=elev), x0=[v0 or (6 if name == '50' else 8), 0, 0.4, 0, 0, 0, 0, -0.1])
    res = np.abs(xdot(a, x, ctl(elevator_deg=elev))[[0, 2, 4]]).max()
    return a, x, flight_values(a, x), res

def glide_sim(name, elev=0.0, seconds=60, **over):
    a = make(name, speed=6 if name == '50' else 8, **over)
    fly(a, ctl(elevator_deg=elev), seconds)
    return summary(a)

def static_margin(a, x, elev=0.0):
    cfg = a.config
    c = ctl(elevator_deg=elev)
    V = math.hypot(x[0], x[2]); al = math.atan2(x[2], x[0])
    S, ch = cfg.span * cfg.chord, cfg.chord
    q = 0.5 * RHO * V * V
    def fm(alpha):
        xx = x.copy(); xx[0] = V * math.cos(alpha); xx[2] = V * math.sin(alpha); xx[4] = 0
        d = xdot(a, xx, c)
        # body-axis aerodynamic force: m*(vdot + omega x v) - gravity; with omega = 0 use vdot directly, gravity is the same for both alphas at equal theta
        Z = cfg.mass * d[2]; X = cfg.mass * d[0]
        L = -Z * math.cos(alpha) + X * math.sin(alpha)
        M = cfg.inertia.y * d[4]
        return L / (q * S), M / (q * S * ch)
    da = math.radians(0.2)
    (l1, m1), (l0, m0) = fm(al + da), fm(al - da)
    return -(m1 - m0) / (l1 - l0), (l1 - l0) / (2 * da)

def solve_incidence(name, target, **over):
    lo, hi = -6.0, 6.0   # more positive incidence (leading edge up) pitches the nose down: faster
    for _ in range(50):
        mid = (lo + hi) / 2
        _, _, fv, res = glide(name, v0=target, tail_incidence=math.radians(mid), **over)
        if fv['V'] < target: lo = mid
        else: hi = mid
    return (lo + hi) / 2

for name, target in (('50', 5.905), ('es', 8.161)):
    for dw in (1.0, 0.96, 0.88, 0.80, 0.72):
        set_variant(V_DW=dw)
        a, x, fv, res = glide(name)
        sm, cla = static_margin(a, x)
        inc = solve_incidence(name, target)
        a2, x2, fv2, _ = glide(name, v0=target, tail_incidence=math.radians(inc))
        sm2, _ = static_margin(a2, x2)
        e10 = glide_sim(name, elev=-2.5, tail_incidence=math.radians(inc))
        e2 = glide_sim(name, elev=-2.0, tail_incidence=math.radians(inc))
        print(f"{name} downwash x{dw:.2f}: neutral glide at 1.4 deg incidence {fv['V']:.2f} m/s (static margin {sm:.3f} c, CLa {cla:.2f}); incidence restoring {target:.2f} m/s: {inc:+.2f} deg, "
              f"static margin {sm2:.3f} c; with it, 2 deg down elevator {e2['V']:.2f} m/s, 10% down {e10['V']:.2f} m/s")
set_variant()
print("--- F9: tail-size sweep, 50 cm, speed after 60 s with 2 deg of down elevator")
for St in (0.0125, 0.010, 0.009, 0.008, 0.007):
    fixed = glide_sim('50', elev=-2.0, horizontal_tail_area=St)
    neutral_fixed = glide_sim('50', elev=0.0, horizontal_tail_area=St)
    inc = solve_incidence('50', 5.905, horizontal_tail_area=St)
    re = glide_sim('50', elev=-2.0, horizontal_tail_area=St, tail_incidence=math.radians(inc))
    a, x, fv, _ = glide('50', v0=5.9, horizontal_tail_area=St, tail_incidence=math.radians(inc))
    sm, _ = static_margin(a, x)
    print(f"tail {St:.4f} m2: incidence 1.4 deg: neutral {neutral_fixed['V']:.2f} m/s, 2 deg down {fixed['V']:.2f} m/s | incidence re-solved {inc:+.2f} deg: 2 deg down {re['V']:.2f} m/s, static margin {sm:.3f} c")
