#!/usr/bin/env python3
"""Gain margin of the 50 cm glider's bank loop (rudder from roll rate and bank), linear analysis.

Loop as in flight/src/control.c: rudder = rudder_per_roll * strength * (m + integral(m)), m = 2*(bank_cmd - roll) - p,
rudder in units of full travel (25 deg). Servo: first-order lag 0.04 s (simulator/src/flight.cpp).
Pure delay: 2.5 ms (mean of five 1 kHz samples) + 2.5 ms (200 Hz estimator hold) + 5 ms (100 Hz frame hold)
+ 2.5 ms (200 Hz supervisor hold) + 0.5 ms = about 13 ms; shown for 8, 13 and 18 ms.
"""
import math, sys
import numpy as np
from v1lib import *

def level_trim(name, V_target, **variant):
    set_variant(**variant)
    a = make(name, speed=V_target)
    # find throttle and elevator for level flight at V_target
    best = None
    thr, elev = 0.3, 0.0
    for it in range(40):
        c = ctl(elevator_deg=elev, throttle=thr)
        x = trim_straight(a, c, x0=[V_target, 0, 0.3, 0, 0, 0, 0, 0.05])
        fv = flight_values(a, x)
        # Newton on (V, sink) wrt (elev, thr) by finite differences
        f = np.array([fv['V'] - V_target, fv['sink']])
        if np.max(np.abs(f)) < 1e-7:
            break
        J = np.zeros((2, 2))
        for k, (de, dt) in enumerate(((0.01, 0), (0, 0.001))):
            c2 = ctl(elevator_deg=elev + de, throttle=thr + dt)
            x2 = trim_straight(a, c2, x0=x)
            f2 = flight_values(a, x2)
            J[:, k] = (np.array([f2['V'] - V_target, f2['sink']]) - f) / (de if de else dt)
        step = np.linalg.solve(J, -f)
        elev += max(-1, min(1, step[0])); thr += max(-0.1, min(0.1, step[1]))
    return a, x, ctl(elevator_deg=elev, throttle=thr), elev, thr

def loop(name, V_target, gain, label, delays=(0.008, 0.013, 0.018), cruise=6.4, **variant):
    a, x, c, elev, thr = level_trim(name, V_target, **variant)
    A = jacobian(a, x, c)
    Al = A[np.ix_(LAT, LAT)]
    d = math.radians(0.2)
    cp = Controls(c.elevator, c.rudder + d, c.throttle, c.aileron)
    cm = Controls(c.elevator, c.rudder - d, c.throttle, c.aileron)
    B = ((xdot(a, x, cp) - xdot(a, x, cm)) / (2 * d))[LAT]
    strength = (cruise / V_target) ** 2
    K = gain * math.radians(25) * strength
    w = np.logspace(0, 2.6, 4000)
    out = []
    for T in delays:
        L = np.zeros(len(w), complex)
        for i, wi in enumerate(w):
            s = 1j * wi
            X = np.linalg.solve(s * np.eye(4) - Al, B)   # states [v, p, r, phi] per rad rudder
            y = X[1] + 2 * X[3]
            L[i] = K * (1 + 1 / s) * y * np.exp(-s * T) / (1 + 0.04 * s)
        # phase crossings of -180 deg: imag changes sign with real < 0
        gm = []
        for i in range(len(w) - 1):
            if L[i].real < 0 and L[i + 1].real < 0 and L[i].imag * L[i + 1].imag < 0:
                t = L[i].imag / (L[i].imag - L[i + 1].imag)
                re = L[i].real + t * (L[i + 1].real - L[i].real)
                gm.append((w[i], -1 / re))
        out.append((T, gm))
    ev = np.linalg.eigvals(Al)
    lat = describe_lat(ev)
    txt = "; ".join(f"T={T*1000:.0f} ms: " + ", ".join(f"GM {g:.2f} at {wc:.1f} rad/s" for wc, g in gm) for T, gm in out)
    print(f"{name} {label:26s} V={V_target:.1f} thr={thr:.3f} roll tau={-1000/lat['roll']:.1f} ms DR w={lat.get('dr_w',0):.2f} z={lat.get('dr_z',0):.3f} | {txt}")
    return out

if __name__ == '__main__':
    for V in (6.4, 7.0):
        loop('50', V, 0.25, 'code')
        loop('50', V, 0.25, 'lattice + flat', V_ANTI=2, V_FLATK='vlm')
        loop('50', V, 0.25, 'lattice, no flat', V_ANTI=2)
        loop('50', V, 0.25, 'uniform x0.63', V_ANTI=1, V_ANTI_F=0.63)
        loop('50', V, 0.25, 'uniform 0.63 + flat', V_ANTI=1, V_ANTI_F=0.63, V_FLATK='vlm')
        loop('50', V, 0.25, 'roll-rate part x0.7', V_PSCALE=0.7)
        loop('50', V, 0.25, 'roll-rate part x0.52', V_PSCALE=0.52)
        loop('50', V, 0.25, 'circ lattice + flat', V_ANTI=3, V_FLATK='vlm')
        loop('50', V, 0.25, 'circ lattice, no flat', V_ANTI=3)
        loop('50', V, 0.25, 'circ lattice + half flat', V_ANTI=3, V_FLATK=-0.06)
        loop('50', V, 0.25, 'circ uniform 0.63', V_ANTI=4, V_ANTI_F=0.63)
        loop('50', V, 0.25, 'circ uniform 0.63 + flat', V_ANTI=4, V_ANTI_F=0.63, V_FLATK='vlm')
    for g in (0.20, 0.15, 0.125):
        loop('50', 6.4, g, f'circ lattice+flat, gain {g}', V_ANTI=3, V_FLATK='vlm')
    set_variant()
