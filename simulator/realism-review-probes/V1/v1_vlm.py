#!/usr/bin/env python3
"""Verifier 1: own vortex-lattice and lifting-line calculation of the wing's lateral loads.

Written from the geometry in sim/src/aircraft.c (aircraft_init), not from a specialist's code.
Body axes: x forward, y right, z down (the code's frame). Rolling moment positive = right wing down.

Lattice: nc chordwise x (6 strips x ns) spanwise horseshoe vortices per half wing. Bound vortex at the
quarter chord of each lattice panel, control point at three quarters. Each horseshoe runs
far wake -> trailing edge -> A -> B -> trailing edge -> far wake. Forces by Kutta-Joukowski
(F = rho * Gamma * U x l) on the bound segment and on the two chordwise legs that lie in the wing.
"""
import sys
import numpy as np

RHO = 1.225


def geometry(span, chord, dih_in_deg, dih_out_deg, nc=6, ns=4, strips=6):
    """Returns dict of arrays for all lattice panels of both half wings."""
    width = span / 2 / strips
    A, B, ATE, BTE, CP, N, strip_index, side_arr = [], [], [], [], [], [], [], []
    for side in (-1, 1):
        y0, z0 = 0.0, 0.0
        for i in range(strips):
            dih = np.radians(dih_in_deg if 2 * i < strips else dih_out_deg)
            cy, sz = np.cos(dih), np.sin(dih)
            up = np.array([0.0, -side * sz, -cy])
            for k in range(ns):
                s_a, s_b = width * k / ns, width * (k + 1) / ns
                inner = np.array([0.0, side * (y0 + s_a * cy), z0 - s_a * sz])
                outer = np.array([0.0, side * (y0 + s_b * cy), z0 - s_b * sz])
                left, right = (outer, inner) if side < 0 else (inner, outer)  # A has the smaller y
                for m in range(nc):
                    x_le = chord / 4 - m * chord / nc
                    xb = x_le - 0.25 * chord / nc
                    xc = x_le - 0.75 * chord / nc
                    x_te = -0.75 * chord
                    A.append(left + [xb, 0, 0]); B.append(right + [xb, 0, 0])
                    ATE.append(left + [x_te, 0, 0]); BTE.append(right + [x_te, 0, 0])
                    CP.append((left + right) / 2 + [xc, 0, 0])
                    N.append(up)
                    strip_index.append(i + (0 if side < 0 else strips))
                    side_arr.append(side)
            y0 += width * cy
            z0 -= width * sz
    g = dict(A=np.array(A), B=np.array(B), ATE=np.array(ATE), BTE=np.array(BTE), CP=np.array(CP),
             N=np.array(N), strip=np.array(strip_index), side=np.array(side_arr),
             span=span, chord=chord, area=span * chord, nstrip=2 * strips, width=width,
             nc=nc, ns=ns)
    return g


def segment_velocity(P, S, E):
    """Velocity at points P (n,3) induced by unit-circulation segments S->E (m,3). Returns (n,m,3)."""
    r1 = P[:, None, :] - S[None, :, :]
    r2 = P[:, None, :] - E[None, :, :]
    r0 = (E - S)[None, :, :]
    cr = np.cross(r1, r2)
    cr2 = np.einsum('ijk,ijk->ij', cr, cr)
    n1 = np.linalg.norm(r1, axis=2)
    n2 = np.linalg.norm(r2, axis=2)
    dot = np.einsum('ijk,ijk->ij', r0 * np.ones_like(r1), r1 / np.maximum(n1, 1e-12)[..., None]
                    - r2 / np.maximum(n2, 1e-12)[..., None])
    lr0 = np.linalg.norm(E - S, axis=1)[None, :]
    ok = cr2 > (1e-7 * lr0) ** 2 * np.maximum(n1 * n2, 1e-12)  # on the line itself: no velocity
    k = np.where(ok, dot / (4 * np.pi * np.where(ok, cr2, 1.0)), 0.0)
    return cr * k[..., None]


def horseshoe_velocity(P, g, wake_dir, far=400.0):
    """(n,m,3) velocity at P from each unit horseshoe."""
    A, B, ATE, BTE = g['A'], g['B'], g['ATE'], g['BTE']
    L = far * g['span']
    AF, BF = ATE + L * wake_dir, BTE + L * wake_dir
    v = segment_velocity(P, AF, ATE)
    v += segment_velocity(P, ATE, A)
    v += segment_velocity(P, A, B)
    v += segment_velocity(P, B, BTE)
    v += segment_velocity(P, BTE, BF)
    return v


def onset(points, Vb, omega):
    """Flow velocity relative to the body at body points: -(V + omega x r)."""
    return -(Vb[None, :] + np.cross(omega[None, :], points))


def solve(g, V=1.0, alpha=0.0, beta=0.0, omega=(0, 0, 0), incidence=0.0, strip_alpha=None,
          wake='stream', leg_forces=True, leg_induced=True):
    """Solves the lattice. incidence: geometric incidence of every panel (rad, includes -alpha0).
    strip_alpha: extra incidence per strip (12 values). Returns dict with roll moment etc."""
    omega = np.array(omega, float)
    Vb = V * np.array([np.cos(alpha) * np.cos(beta), np.sin(beta), np.sin(alpha) * np.cos(beta)])
    U_inf = -Vb
    wake_dir = U_inf / np.linalg.norm(U_inf) if wake == 'stream' else np.array([-1.0, 0, 0])
    n = len(g['CP'])
    inc = np.full(n, incidence)
    if strip_alpha is not None:
        inc = inc + np.asarray(strip_alpha)[g['strip']]
    W = horseshoe_velocity(g['CP'], g, wake_dir)
    AIC = np.einsum('ijk,ik->ij', W, g['N'])
    Uc = onset(g['CP'], Vb, omega)
    xhat = np.array([1.0, 0, 0])
    # normal tilted aft by the incidence: n*cos(i) - xhat*sin(i)
    ntilt = g['N'] * np.cos(inc)[:, None] - xhat[None, :] * np.sin(inc)[:, None]
    rhs = -np.einsum('ik,ik->i', Uc, ntilt)
    G = np.linalg.solve(AIC, rhs)

    F = np.zeros((n, 3))
    M = np.zeros(3)
    segs = [(g['A'], g['B'])]
    if leg_forces:
        segs += [(g['ATE'], g['A']), (g['B'], g['BTE'])]
    Fpanel = np.zeros((n, 3))
    for (S, E) in segs:
        mid = (S + E) / 2
        Ut = onset(mid, Vb, omega)
        if leg_induced or S is g['A']:
            Ut = Ut + np.einsum('ijk,j->ik', horseshoe_velocity(mid, g, wake_dir), G)
        f = RHO * G[:, None] * np.cross(Ut, E - S)
        Fpanel += f
        M += np.cross(mid, f).sum(axis=0)
    Ftot = Fpanel.sum(axis=0)
    q = 0.5 * RHO * V * V
    S_ref, b = g['area'], g['span']
    # lift = force along -z_stability; for small alpha use -Fz*cos(alpha)+Fx*sin(alpha)
    lift = -Ftot[2] * np.cos(alpha) + Ftot[0] * np.sin(alpha)
    # strip normal-force coefficient (force along the strip's own "up")
    cn = np.zeros(g['nstrip'])
    strip_area = g['width'] * g['chord']
    for s in range(g['nstrip']):
        sel = g['strip'] == s
        cn[s] = np.einsum('ik,ik->', Fpanel[sel], g['N'][sel]) / (q * strip_area)
    return dict(CL=lift / (q * S_ref), Cl=M[0] / (q * S_ref * b), Cn=M[2] / (q * S_ref * b),
                CY=Ftot[1] / (q * S_ref), cn=cn, gamma=G)


def derivatives(g, alpha_geo, label, wake='stream', leg_forces=True, leg_induced=True):
    """alpha_geo: body angle of attack; wing incidence 2 deg and zero-lift angle -4 deg are added."""
    inc = np.radians(2.0 + 4.0)
    kw = dict(wake=wake, leg_forces=leg_forces, leg_induced=leg_induced)
    base = solve(g, alpha=alpha_geo, incidence=inc, **kw)
    da = np.radians(0.5)
    cla = (solve(g, alpha=alpha_geo + da, incidence=inc, **kw)['CL'] - solve(g, alpha=alpha_geo - da, incidence=inc, **kw)['CL']) / (2 * da)
    db = np.radians(1.0)
    rp = solve(g, alpha=alpha_geo, beta=db, incidence=inc, **kw)
    rm = solve(g, alpha=alpha_geo, beta=-db, incidence=inc, **kw)
    clb = (rp['Cl'] - rm['Cl']) / (2 * db)
    phat = 0.02
    p = phat * 2 * 1.0 / g['span']
    pp = solve(g, alpha=alpha_geo, omega=(p, 0, 0), incidence=inc, **kw)
    pm = solve(g, alpha=alpha_geo, omega=(-p, 0, 0), incidence=inc, **kw)
    clp = (pp['Cl'] - pm['Cl']) / (2 * phat)
    cnp = (pp['Cn'] - pm['Cn']) / (2 * phat)
    print(f"{label:38s} CL={base['CL']:.3f} CLa={cla:.3f} Clp={clp:.4f} Clb={clb:.4f} Cnp={cnp:.4f}")
    return dict(CL=base['CL'], CLa=cla, Clp=clp, Clb=clb)


def antisym_matrix(g, a_code, wake='stream'):
    """6x6 matrix G: effective antisymmetric strip angle (in the code's sense, lift = a_code*angle)
    per unit antisymmetric angle on strip pair j. Rows/cols: strips root..tip of the right half."""
    ns = g['nstrip'] // 2
    out = np.zeros((ns, ns))
    d = np.radians(1.0)
    for j in range(ns):
        sa = np.zeros(g['nstrip'])
        sa[ns + j] = d      # right strip j
        sa[j] = -d          # left strip j (mirror)
        r = solve(g, alpha=0.0, incidence=0.0, strip_alpha=sa, wake=wake)
        anti = (r['cn'][ns:] - r['cn'][:ns]) / 2
        out[:, j] = anti / (a_code * d)
    return out


def lifting_line(AR, a0=2 * np.pi, n=200):
    """Prandtl lifting line, flat rectangular wing. Returns CLa, Clp, and the rolling-moment factor
    for inner/outer step dihedral: Clb = -(k_in*dih_in + k_out*dih_out) for dihedral in rad."""
    k = np.arange(1, n + 1)
    theta = (np.arange(1, n + 1) - 0.5) * np.pi / n
    # y = (b/2) cos(theta), from +tip to -tip.  alpha = mu-term sum + induced
    mu = a0 / (4 * AR)  # c*a0/(4b)
    Mx = np.sin(np.outer(theta, k)) * (1 + mu * k[None, :] / np.sin(theta)[:, None])
    def coeffs(alpha):
        return np.linalg.solve(Mx, mu * alpha)
    A = coeffs(np.ones(n))
    cla = np.pi * AR * A[0]
    eta = np.cos(theta)
    A = coeffs(eta)                    # alpha = (pb/2V) * eta
    clp = -np.pi * AR * A[1] / 4
    A = coeffs(np.where(np.abs(eta) < 0.5, np.sign(eta), 0.0))
    kin = np.pi * AR * A[1] / 4
    A = coeffs(np.where(np.abs(eta) >= 0.5, np.sign(eta), 0.0))
    kout = np.pi * AR * A[1] / 4
    return cla, clp, kin, kout


if __name__ == '__main__':
    np.set_printoptions(precision=4, suppress=True, linewidth=160)
    cases = {'50cm': (0.50, 0.11, 4, 16), 'EasyStar': (1.366, 0.205, 4, 8)}
    nc = int(sys.argv[1]) if len(sys.argv) > 1 else 6
    ns = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    for name, (b, c, di, do) in cases.items():
        AR = b / c
        a_code = 2 * np.pi / (1 + 2 / AR)
        strip_clp = -a_code / 6
        strip_clb = -a_code * (np.radians(di) * (1 / 32) + np.radians(do) * (3 / 32)) * 2 / 1 * 1.0
        print(f"== {name}: AR={AR:.3f} a_code={a_code:.3f}  strip estimates (flat-wing integrals): Clp={strip_clp:.4f} Clb={strip_clb:.4f}")
        cla, clp, kin, kout = lifting_line(AR)
        clb_ll = -(kin * np.radians(di) + kout * np.radians(do))
        print(f"   lifting line (a0=2pi): CLa={cla:.3f} Clp={clp:.4f} Clb(dihedral)={clb_ll:.4f}"
              f"  ratios to strip: Clp {clp/strip_clp:.3f}  Clb {clb_ll/strip_clb:.3f}")
        flat = geometry(b, c, 0, 0, nc=nc, ns=ns)
        poly = geometry(b, c, di, do, nc=nc, ns=ns)
        for alpha_deg in (-6.0, 0.0, 3.0):
            a = np.radians(alpha_deg)
            derivatives(flat, a, f"   flat  wing alpha_body={alpha_deg:+.0f}")
        res = {}
        for alpha_deg in (-6.0, 0.0, 3.0):
            a = np.radians(alpha_deg)
            res[alpha_deg] = derivatives(poly, a, f"   polyhedral alpha_body={alpha_deg:+.0f}")
        derivatives(poly, np.radians(3.0), "   polyhedral a=+3, body-fixed wake", wake='body')
        derivatives(poly, np.radians(3.0), "   polyhedral a=+3, bound legs only", leg_forces=False)
        derivatives(poly, np.radians(3.0), "   polyhedral a=+3, legs onset only", leg_induced=False)
        r0, r3 = res[0.0], res[3.0]
        slope = (r3['Clb'] - r0['Clb']) / (r3['CL'] - r0['CL'])
        clb0 = r0['Clb'] - slope * r0['CL']
        print(f"   Clb = {clb0:.4f} + ({slope:.4f}) * CL    [classical flat rectangular wing: -0.75/AR + 0.05 = {-0.75/AR+0.05:.4f}, -0.75/AR = {-0.75/AR:.4f}]")
        print(f"   ratios lattice/strip: Clp {r0['Clp']/strip_clp:.3f}; dihedral part of Clb {clb0/strip_clb:.3f}")
        G = antisym_matrix(poly, a_code)
        print("   antisymmetric coupling matrix G (rows: strip root..tip, cols: source strip):")
        print(G)
        print("   G as C initialiser:")
        print("{" + ",\n".join("{" + ", ".join(f"{v:.5f}" for v in row) + "}" for row in G) + "}")
        # check: roll damping and dihedral from G
        w = b / 12
        eta_y = (np.arange(6) + 0.5) * w  # along the surface, approx y
        clp_G = -a_code * 2 * np.sum((G @ (eta_y / (b / 2))) * eta_y * w * c) / (b * c * b)
        dih = np.radians(np.array([di] * 3 + [do] * 3))
        clb_G = -a_code * 2 * np.sum((G @ dih) * eta_y * w * c) / (b * c * b)
        print(f"   from G (flat-arm approximation): Clp={clp_G:.4f}  Clb(dihedral)={clb_G:.4f}")
