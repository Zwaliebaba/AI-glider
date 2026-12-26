#!/usr/bin/env python3
"""Claim 3: steady bank with a small built-in asymmetry, at zero rudder and at the 1 deg fallback rudder.
Strip model of the repository, and the lattice-corrected wing (circulation coupling + flat-wing term)."""
from v1lib import *
def run(name, rud, seconds=90, **var):
    set_variant(**var)
    a = make(name, speed=6 if name == '50' else 8)
    fly(a, ctl(rudder_deg=rud), seconds)
    s = summary(a)
    return f"bank {s['bank']:6.1f} V {s['V']:5.2f} sink {s['sink']:5.2f}"
lat = dict(V_ANTI=3, V_FLATK='vlm')
for name in ('50', 'es'):
    for label, base in (('strip (code)', {}), ('lattice wing', lat)):
        print(f"--- {name} {label}")
        print(f"  symmetric:        rudder 0: {run(name, 0, **base)} | rudder 1: {run(name, 1, **base)}")
        for warp in (0.5, -0.5, 0.25, -0.25):
            print(f"  warp {warp:+.2f} deg:   rudder 0: {run(name, 0, V_WARP=warp, **base)} | rudder 1: {run(name, 1, V_WARP=warp, **base)}")
        for fin in (1.0, -1.0, 0.5, -0.5):
            print(f"  fin  {fin:+.2f} deg:   rudder 0: {run(name, 0, V_FIN=fin, **base)} | rudder 1: {run(name, 1, V_FIN=fin, **base)}")
# rudder angle at which the sink after 90 s passes 2 m/s, 50 cm
def sink_at(name, rud, **var):
    set_variant(**var)
    a = make(name, speed=6 if name == '50' else 8)
    fly(a, ctl(rudder_deg=rud), 90)
    return summary(a)['sink']
def threshold(name, **var):
    lo, hi = 0.0, 8.0
    for _ in range(18):
        mid = (lo + hi) / 2
        if sink_at(name, mid, **var) > 2.0: hi = mid
        else: lo = mid
    return hi
for name in ('50', 'es'):
    print(f"{name}: rudder at which sink passes 2 m/s: strip {threshold(name):.2f} deg; strip + warp making it worse {threshold(name, V_WARP=-0.5):.2f} / {threshold(name, V_WARP=0.5):.2f};"
          f" lattice {threshold(name, **lat):.2f}; lattice + warp {threshold(name, V_WARP=-0.5, **lat):.2f} / {threshold(name, V_WARP=0.5, **lat):.2f}")
set_variant()
