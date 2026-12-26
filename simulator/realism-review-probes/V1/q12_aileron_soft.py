#!/usr/bin/env python3
"""Claim 8: rolling moment against aileron deflection near the stall, EasyStar."""
import math
import numpy as np
from v1lib import *
set_variant(V_BLEND=12, V_FLOOR=0.9)
def trim_at(V):
    lo, hi = -5.0, 5.0
    for _ in range(50):
        mid = (lo + hi) / 2
        a = make('es'); x = trim_straight(a, ctl(elevator_deg=mid), x0=[V, 0, 0.5, 0, 0, 0, 0, 0])
        if flight_values(a, x)['V'] > V: lo = mid
        else: hi = mid
    a = make('es'); x = trim_straight(a, ctl(elevator_deg=lo), x0=[V, 0, 0.5, 0, 0, 0, 0, 0])
    return a, x, lo
for V in (7.0, 7.5, 8.4):
    a, x, elev = trim_at(V)
    def roll_acc(ail):
        return xdot(a, x, ctl(elevator_deg=elev, aileron_deg=ail))[3]
    lin = roll_acc(0.5) / 0.5
    row = []
    zero = None
    prev = None
    for ail in np.arange(1, 25.01, 0.1):
        r = roll_acc(ail)
        if prev is not None and prev > 0 and r <= 0 and zero is None: zero = ail
        prev = r
    rev = [ail for ail in np.arange(1, 25.01, 0.1) if roll_acc(ail) < 0]
    txt = " ".join(f"{ail:.0f}:{roll_acc(ail)/(lin*ail)*100:.0f}%" for ail in (2, 4, 6, 8, 10, 12, 14, 16, 20, 25))
    print(f"EasyStar at {V} m/s ({V/6.59:.2f} x stall), elevator {elev:+.2f}: rolling moment as share of linear, by aileron deg: {txt}; zero at {zero}; reversed from {min(rev) if rev else None} to {max(rev) if rev else None}")
    # step response
    for ail in (5, 10):
        b = make('es'); 
        b.state.velocity = Vec3(*(quat_R(euler_quat(0, x[7], 0)) @ np.array([x[0], 0, x[2]])))
        b.state.attitude = euler_quat(0, x[7], 0)
        c = ctl(elevator_deg=elev, aileron_deg=ail)
        out = []
        for i in range(1000):
            lib.aircraft_step(C.byref(b), C.byref(c), Vec3(0, 0, 0), 0.001)
            if i + 1 in (250, 500, 1000): out.append(f"{(i+1)/1000:.2f} s: {math.degrees(roll_of(b.state.attitude)):+.1f}")
        print(f"   {ail} deg aileron step, bank after " + ", ".join(out))
