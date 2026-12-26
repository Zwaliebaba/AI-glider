#!/usr/bin/env python3
"""Eigenvalues of the 8-state linearisation printed by p14_modes. Usage: p14_modes | p14_modes.py"""
import sys, numpy as np
lines = [l.split() for l in sys.stdin if l.strip()]
i = 0
while i < len(lines):
    name, V, alpha = lines[i][0], float(lines[i][1]), float(lines[i][2])
    A = np.array([[float(x) for x in lines[i + 1 + k]] for k in range(8)])
    i += 9
    lon = A[np.ix_([0, 2, 4, 7], [0, 2, 4, 7])]
    lat = A[np.ix_([1, 3, 5, 6], [1, 3, 5, 6])]
    def show(tag, M):
        ev = np.linalg.eigvals(M)
        out = []
        done = set()
        for k, e in enumerate(ev):
            if k in done: continue
            if abs(e.imag) > 1e-9:
                for m in range(k + 1, len(ev)):
                    if m not in done and abs(ev[m] - np.conj(e)) < 1e-6: done.add(m)
                wn = abs(e); z = -e.real / wn
                out.append((wn, f"oscillation: period {2*np.pi/abs(e.imag):6.3f} s, damping ratio {z:+.3f}, natural frequency {wn:6.2f} rad/s"))
            else:
                tc = -1 / e.real if e.real != 0 else float('inf')
                kind = f"time constant {tc:7.3f} s" if e.real < 0 else f"UNSTABLE, doubles in {np.log(2)/e.real:6.2f} s"
                out.append((abs(e.real), f"real root {e.real:+9.4f} 1/s: {kind}"))
        for _, s in sorted(out, reverse=True): print(f"    {tag}: {s}")
    print(f"{name}: glide at V = {V:.3f} m/s, alpha_body = {alpha:.3f} deg")
    show("longitudinal", lon)
    show("lateral     ", lat)
