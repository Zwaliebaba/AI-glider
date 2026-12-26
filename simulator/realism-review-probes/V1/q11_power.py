#!/usr/bin/env python3
"""Claim 7: full-throttle flight. (a) stability of the wings-level climb, (b) propeller reaction torque,
(c) thrust line above the centre of gravity (EasyStar)."""
import math
import numpy as np
from v1lib import *

def climb_trim(name, elev=0.0, thr=1.0, v0=None):
    a = make(name)
    c = ctl(elevator_deg=elev, throttle=thr)
    x = trim_straight(a, c, x0=[v0 or (6 if name == '50' else 8), 0, 0.3, 0, 0, 0, 0, 0.3])
    return a, x, c

print("(a) wings-level full-throttle climb")
for name in ('50', 'es'):
    set_variant()
    a, x, c = climb_trim(name)
    fv = flight_values(a, x)
    lon, lat = modes(jacobian(a, x, c))
    d = describe_lat(lat)
    # from 1 deg of bank
    b = make(name, speed=6 if name == '50' else 8, bank_deg=1.0)
    hist = []
    dt = 0.002
    for i in range(int(40 / dt)):
        lib.aircraft_step(C.byref(b), C.byref(c), Vec3(0, 0, 0), dt)
        if i * dt >= 30: hist.append(-b.state.velocity.z)
    s = summary(b)
    print(f"{name}: climb {-fv['sink']:.2f} m/s at {fv['V']:.2f} m/s, pitch {fv['theta']:.1f} deg; spiral root {d['spiral']:+.3f}/s (doubles in {math.log(2)/d['spiral']:.1f} s); "
          f"from 1 deg of bank: climb at 30-40 s {min(hist):.2f}..{max(hist):.2f} (mean {np.mean(hist):.2f}) m/s, bank at 40 s {s['bank']:.1f} deg, speed {s['V']:.2f}")

print("(b) propeller reaction torque, 50 cm, aircraft_test conditions (6 m/s, 40 s at full throttle)")
def lateral_trim(name, thr=1.0, **var):
    set_variant(**var)
    a = make(name)
    # unknowns u, v, w, phi, theta, rudder; equations: all six accelerations zero with p=q=r=0
    z = np.array([6.0 if name == '50' else 8, 0, 0.3, 0, 0.3, 0.0])
    def f(z):
        x = np.array([z[0], z[1], z[2], 0, 0, 0, z[3], z[4]])
        c = Controls(0, z[5], thr, 0)
        return xdot(a, x, c)[:6]
    for _ in range(60):
        r = f(z)
        if np.abs(r).max() < 1e-10: break
        J = np.zeros((6, 6))
        for k in range(6):
            d = 1e-6; zp = z.copy(); zp[k] += d; zm = z.copy(); zm[k] -= d
            J[:, k] = (f(zp) - f(zm)) / (2 * d)
        step = np.linalg.solve(J, -r)
        m = np.abs(step / np.array([1, 1, 0.5, 0.2, 0.1, 0.1])).max()
        if m > 1: step /= m
        z += step
    return z, np.abs(f(z)).max()
for qt in (0.0, 0.003, 0.005, 0.008, 0.012):
    set_variant(V_QT=qt)
    a = make('50', speed=6)
    fly(a, ctl(throttle=1), 40)
    s = summary(a)
    z, res = lateral_trim('50', V_QT=qt)
    print(f"Q/T = {qt:.3f} m: after 40 s hands-off: climb {-s['sink']:.2f} m/s, bank {s['bank']:.1f} deg, speed {s['V']:.2f} | straight climb needs rudder {math.degrees(z[5]):+.2f} deg, "
          f"sideslip {math.degrees(math.atan2(z[1], z[0])):+.2f} deg, bank {math.degrees(z[3]):+.2f} deg (residual {res:.1e})")

print("(c) EasyStar thrust line above the centre of gravity")
for tz in (0.0, 0.03, 0.05, 0.075, 0.10):
    set_variant(V_TZ=tz)
    a, x, c = climb_trim('es')
    fv = flight_values(a, x)
    # elevator to hold 8.4 m/s at full throttle
    lo, hi = -10.0, 25.0
    for _ in range(40):
        mid = (lo + hi) / 2
        a2, x2, c2 = climb_trim('es', elev=mid, v0=8.4)
        if flight_values(a2, x2)['V'] > 8.4: lo = mid
        else: hi = mid
    b = make('es', speed=8); fly(b, ctl(throttle=1), 40); s = summary(b)
    print(f"thrust line {tz:.3f} m: hands-off full throttle trims at {fv['V']:.2f} m/s, climb {-fv['sink']:.2f} m/s (time simulation 40 s: {s['V']:.2f} m/s, climb {-s['sink']:.2f}); elevator to hold 8.4 m/s: {lo:+.1f} deg")
set_variant()
