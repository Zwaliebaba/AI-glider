#!/usr/bin/env python3
"""Bank and sink after 60 s (and 120 s) of fixed rudder, code against the lateral variants."""
from v1lib import *
cases = [('code', {}), ('lattice + flat', dict(V_ANTI=2, V_FLATK='vlm')), ('lattice, no flat', dict(V_ANTI=2)),
         ('uniform 0.63', dict(V_ANTI=1, V_ANTI_F=0.63)), ('uniform 0.69', dict(V_ANTI=1, V_ANTI_F=0.69)), ('lattice circ + flat', dict(V_ANTI=3, V_FLATK='vlm')), ('circ uniform 0.63', dict(V_ANTI=4, V_ANTI_F=0.63)), ('circ uniform 0.69', dict(V_ANTI=4, V_ANTI_F=0.69))]
for name, v0 in (('50', 6), ('es', 8)):
    for label, var in cases:
        set_variant(**var)
        out = []
        for rud in (1, 2, 3, 5):
            a = make(name, speed=v0)
            fly(a, ctl(rudder_deg=rud), 60)
            s = summary(a)
            out.append(f"rud {rud}: bank {s['bank']:6.1f} V {s['V']:5.2f} sink {s['sink']:5.2f}")
        print(f"{name:3s} {label:18s} | " + " | ".join(out))
set_variant()
