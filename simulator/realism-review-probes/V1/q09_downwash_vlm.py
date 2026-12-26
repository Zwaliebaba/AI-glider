#!/usr/bin/env python3
"""Claim 6: downwash gradient at the tail from the verifier's own lattice, against the code's 2*CL/(pi*AR)."""
import numpy as np, math
import v1_vlm as vlm
cases = {'50cm': (0.50, 0.11, 4, 16, 0.25 + 0.006, 0.0125), 'EasyStar': (1.366, 0.205, 4, 8, 0.55 + 0.020, 0.045)}
for name, (b, c, di, do, lt, St) in cases.items():
    AR = b / c
    a_code = 2 * math.pi / (1 + 2 / AR)
    g = vlm.geometry(b, c, di, do, nc=6, ns=4)
    bt = math.sqrt(St * 4.0)  # tail aspect ratio 4
    ys = np.linspace(-bt / 2, bt / 2, 9)
    res = {}
    for wake in ('stream', 'body'):
        eps = []
        for alpha_deg in (1.0, 3.0):
            alpha = math.radians(alpha_deg)
            r = vlm.solve(g, alpha=alpha, incidence=math.radians(6.0), wake=wake)
            Vb = np.array([math.cos(alpha), 0, math.sin(alpha)])
            wake_dir = -Vb if wake == 'stream' else np.array([-1.0, 0, 0])
            P = np.array([[-lt, y, 0.0] for y in ys])
            v = np.einsum('ijk,j->ik', vlm.horseshoe_velocity(P, g, wake_dir), r['gamma'])
            # downwash angle: induced velocity along +z (down) over V=1; centre and tail-span mean
            eps.append((r['CL'], v[len(ys) // 2, 2], np.mean(v[:, 2])))
        dcl = eps[1][0] - eps[0][0]; da = math.radians(2.0)
        res[wake] = ((eps[1][1] - eps[0][1]) / da, (eps[1][2] - eps[0][2]) / da, dcl / da, (eps[1][1] - eps[0][1]) / dcl, (eps[1][2] - eps[0][2]) / dcl)
    code_grad_per_cl = 2 / (math.pi * AR)
    for wake, (dc, dm, cla, pc, pm) in res.items():
        print(f"{name:8s} wake={wake:6s}: lattice CLa={cla:.3f}; d(eps)/d(alpha): centre {dc:.3f}, mean over tail span {dm:.3f}; eps per CL: centre {pc:.4f}, mean {pm:.4f}"
              f"  | code: eps per CL {code_grad_per_cl:.4f}, d(eps)/d(alpha) {code_grad_per_cl * a_code:.3f} (x mean cos dihedral {code_grad_per_cl * a_code * (math.cos(math.radians(di)) + math.cos(math.radians(do))) / 2:.3f})"
              f"  | lattice/code gradient (tail-span mean): {dm / (code_grad_per_cl * a_code * (math.cos(math.radians(di)) + math.cos(math.radians(do))) / 2):.2f}")
    # DATCOM form, from memory: 4.44*(KA*Kl*KH)^1.19
    KA = 1 / AR - 1 / (1 + AR ** 1.7); KH = 1 / (2 * lt / b) ** (1 / 3)
    print(f"{name:8s} DATCOM form (from memory): {4.44 * (KA * KH) ** 1.19:.3f}")
