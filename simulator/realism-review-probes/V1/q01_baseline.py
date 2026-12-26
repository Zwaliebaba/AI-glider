#!/usr/bin/env python3
"""Baseline facts and lateral derivatives of the code and of the lattice-corrected variant."""
import math, sys
import numpy as np
from v1lib import *

def report(name, label, **variant):
    set_variant(**variant)
    a = make(name, speed=6 if name == '50' else 8)
    c = ctl()
    fly(a, c, 60)
    x = trim_straight(a, c)
    fv = flight_values(a, x)
    A = jacobian(a, x, c)
    lon, lat = modes(A)
    d = describe_lat(lat)
    lc = lateral_coefficients(a, x, c)
    S = a.config.span * a.config.chord
    CL = a.config.mass * G0 * math.cos(math.radians(fv['theta'] - fv['alpha'])) / (0.5 * RHO * fv['V'] ** 2 * S)
    print(f"{name:3s} {label:28s} V={fv['V']:.3f} sink={fv['sink']:.3f} CL={CL:.3f} | Clp={lc['Clp']:.4f} Clb={lc['Clb']:.4f} "
          f"Clr={lc['Clr']:.4f} Cnb={lc['Cnb']:.4f} Cnr={lc['Cnr']:.4f} Cnp={lc['Cnp']:.4f} | roll tau={-1000/d['roll']:.1f} ms "
          f"spiral={d['spiral']:+.4f}/s DR w={d.get('dr_w', float('nan')):.2f} z={d.get('dr_z', float('nan')):.3f}")
    return lc, d

for name in ('50', 'es'):
    base, _ = report(name, 'code')
    lat, _ = report(name, 'lattice G + flat term', V_ANTI=2, V_FLATK='vlm')
    print(f"    ratios code/lattice: Clp {base['Clp']/lat['Clp']:.3f}  Clb {base['Clb']/lat['Clb']:.3f}  Clb/Clp gain x{(lat['Clb']/lat['Clp'])/(base['Clb']/base['Clp']):.3f}")
    report(name, 'lattice G, no flat term', V_ANTI=2)
    f = 0.63 if name == '50' else 0.69
    b, _ = report(name, f'uniform anti x{f}', V_ANTI=1, V_ANTI_F=f)
    report(name, 'roll-rate part x0.52', V_PSCALE=0.52)
set_variant()
