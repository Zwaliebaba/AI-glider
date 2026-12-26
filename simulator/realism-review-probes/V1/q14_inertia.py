#!/usr/bin/env python3
"""Claim 10: short period against pitch inertia, and the glide speed against a balance shift (50 cm)."""
import math
import numpy as np
from v1lib import *
def sp(**var):
    set_variant(**var)
    a = make('50'); c = ctl()
    x = trim_straight(a, c, x0=[6, 0, 0.4, 0, 0, 0, 0, -0.1])
    lon, lat = modes(jacobian(a, x, c))
    cx = sorted([e for e in lon if e.imag > 1e-9], key=lambda e: -abs(e))
    fv = flight_values(a, x)
    s, p = cx[0], cx[1]
    return f"V={fv['V']:.2f} short period w={abs(s):.1f} rad/s z={-s.real/abs(s):.2f}; phugoid T={2*math.pi/p.imag:.2f} s z={-p.real/abs(p):.3f}"
for k in (1.0, 1.5, 2.13):
    print(f"Iyy x{k}: {sp(V_IYY=k)}")
for cg in (0.0028, -0.0028):
    print(f"centre of gravity {cg*1000:+.1f} mm forward: {sp(V_CG=cg)}")
set_variant()
