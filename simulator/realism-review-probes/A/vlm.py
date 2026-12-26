#!/usr/bin/env python3
"""Vortex-lattice reference for the wing (and wing + horizontal tail) of both airframes.

Purpose: an independent inviscid lifting-surface solution with the SAME inputs as the strip
model of sim/src/aircraft.c (same planform, same polyhedral, section slope 2*pi), so that the
difference isolates what the strips lose by not influencing each other.

Frames as in the code: body x forward, y right, z down. Horseshoe vortices with the bound
segment on the panel quarter chord, control point at three quarters, trailing legs along the
chord to the trailing edge and then along the free stream. Forces by Kutta-Joukowski on the
bound segments. numpy only, single thread.
"""
import csv
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np

RHO = 1.225


def seg(P, A, B):
    """Velocity at P (n,3) induced by unit-strength straight segments A->B (m,3): (n,m,3)."""
    r1 = P[:, None, :] - A[None, :, :]
    r2 = P[:, None, :] - B[None, :, :]
    r0 = (B - A)[None, :, :]
    cr = np.cross(r1, r2)
    n2 = np.sum(cr * cr, axis=2)
    n1 = np.linalg.norm(r1, axis=2)
    n2r = np.linalg.norm(r2, axis=2)
    k = np.sum(r0 * (r1 / np.maximum(n1, 1e-12)[..., None] - r2 / np.maximum(n2r, 1e-12)[..., None]), axis=2)
    ok = n2 > 1e-14
    f = np.where(ok, k / np.where(ok, n2, 1.0), 0.0) / (4 * np.pi)
    return cr * f[..., None]


def semi(P, A, d):
    """Velocity at P by unit-strength semi-infinite lines from A (m,3) to infinity along d."""
    r = P[:, None, :] - A[None, :, :]
    cr = np.cross(np.broadcast_to(d, r.shape), r)
    n2 = np.sum(cr * cr, axis=2)
    rn = np.linalg.norm(r, axis=2)
    k = 1 + np.sum(r * d, axis=2) / np.maximum(rn, 1e-12)
    ok = n2 > 1e-14
    f = np.where(ok, k / np.where(ok, n2, 1.0), 0.0) / (4 * np.pi)
    return cr * f[..., None]


class Lattice:
    def __init__(self):
        self.A, self.B, self.At, self.Bt, self.cp, self.up, self.theta, self.tag, self.strip = [], [], [], [], [], [], [], [], []
        self.width, self.chord = [], []
        self.leg_forces = True

    def add_surface(self, x_qc, chord, edges_yz, theta, nc, tag, strips=None):
        """edges_yz: list of (y, z) span stations from left tip to right tip. theta: incidence
        minus zero-lift angle per span interval (rad). strips: label per interval."""
        x_le, x_te = x_qc + 0.25 * chord, x_qc - 0.75 * chord
        for j in range(len(edges_yz) - 1):
            (y1, z1), (y2, z2) = edges_yz[j], edges_yz[j + 1]
            t = np.array([0.0, y2 - y1, z2 - z1])
            w = np.linalg.norm(t)
            t /= w
            up = np.cross(t, np.array([1.0, 0, 0]))  # y x x = -z: points up (negative z) for a level strip
            for i in range(nc):
                xb = x_le - (i + 0.25) * chord / nc
                xc = x_le - (i + 0.75) * chord / nc
                self.A.append([xb, y1, z1]); self.B.append([xb, y2, z2])
                self.At.append([x_te, y1, z1]); self.Bt.append([x_te, y2, z2])
                self.cp.append([xc, 0.5 * (y1 + y2), 0.5 * (z1 + z2)])
                self.up.append(up); self.theta.append(theta[j]); self.tag.append(tag)
                self.strip.append(-1 if strips is None else strips[j])
                self.width.append(w); self.chord.append(chord)

    def finish(self):
        for k in ("A", "B", "At", "Bt", "cp", "up"):
            setattr(self, k, np.array(getattr(self, k), dtype=float))
        self.theta = np.array(self.theta); self.tag = np.array(self.tag); self.strip = np.array(self.strip)
        self.width = np.array(self.width); self.chord = np.array(self.chord)
        self.mid = 0.5 * (self.A + self.B)
        return self

    def influence(self, P, d):
        return (seg(P, self.A, self.B) + seg(P, self.B, self.Bt) + semi(P, self.Bt, d)
                + seg(P, self.At, self.A) - semi(P, self.At, d))

    def solve(self, V, alpha, beta=0.0, omega=(0, 0, 0), dtheta=None):
        """Returns dict with forces (N) and moments (N m) in body axes about the origin (CG)."""
        vb = V * np.array([np.cos(alpha) * np.cos(beta), np.sin(beta), np.sin(alpha) * np.cos(beta)])
        d = -vb / np.linalg.norm(vb)
        om = np.array(omega, dtype=float)
        th = self.theta if dtheta is None else self.theta + dtheta
        n = self.up * np.cos(th)[:, None] - np.array([1.0, 0, 0])[None, :] * np.sin(th)[:, None]
        vrel_cp = -(vb[None, :] + np.cross(np.broadcast_to(om, self.cp.shape), self.cp))
        W = self.influence(self.cp, d)
        Amat = np.einsum("ijk,ik->ij", W, n)
        gamma = np.linalg.solve(Amat, -np.sum(vrel_cp * n, axis=1))
        Wm = self.influence(self.mid, d)
        vind = np.einsum("ijk,j->ik", Wm, gamma)
        vtot = -(vb[None, :] + np.cross(np.broadcast_to(om, self.mid.shape), self.mid)) + vind
        F = RHO * gamma[:, None] * np.cross(vtot, self.B - self.A)
        M = np.cross(self.mid, F)
        # Chordwise parts of the horseshoe that lie on the wing (bound vortex to trailing edge).
        # Linear lifting-surface theory loads them with the free stream (and rotation) only:
        # dp = rho (V x gamma). They carry the rolling moment of a flat wing in sideslip.
        Fleg = np.zeros_like(F); Mleg = np.zeros_like(M)
        if self.leg_forces:
            for P0, P1 in ((self.At, self.A), (self.B, self.Bt)):
                pm = 0.5 * (P0 + P1)
                vr = -(vb[None, :] + np.cross(np.broadcast_to(om, pm.shape), pm))
                f = RHO * gamma[:, None] * np.cross(vr, P1 - P0)
                Fleg += f; Mleg += np.cross(pm, f)
        return {"F": F + Fleg, "M": M + Mleg, "Fbound": F, "gamma": gamma, "vb": vb, "d": d}


def model_edges(span, inner, outer, per_half=6, sub=4):
    """Span stations of the code's polyhedral wing; `sub` lattice strips per model panel."""
    w = span / 2 / per_half
    right = [(0.0, 0.0)]
    labels = []
    y = z = 0.0
    for i in range(per_half):
        dih = inner if 2 * i < per_half else outer
        for s in range(sub):
            y += w / sub * np.cos(dih); z -= w / sub * np.sin(dih)
            right.append((y, z)); labels.append(i)
    left = [(-yy, zz) for (yy, zz) in right[:0:-1]]
    return left + right, [f"L{l}" for l in labels[::-1]] + [f"R{l}" for l in labels]


def coefs(res, V, S, b, c, alpha):
    F = res["F"].sum(axis=0); M = res["M"].sum(axis=0)
    q = 0.5 * RHO * V * V
    vb = res["vb"]; drag_dir = -vb / np.linalg.norm(vb)
    CD = np.dot(F, drag_dir) / (q * S)
    CL = (F[0] * np.sin(alpha) - F[2] * np.cos(alpha)) / (q * S)
    return {"CL": CL, "CD": CD, "CY": F[1] / (q * S), "Cl": M[0] / (q * S * b), "Cm": M[1] / (q * S * c), "Cn": M[2] / (q * S * b)}


AIRFRAMES = {
    "50cm": dict(span=0.50, chord=0.11, inner=np.radians(4), outer=np.radians(16), inc=np.radians(2), xqc=0.006,
                 lt=0.25, St=0.0125, it=np.radians(1.4), tau_a=0.0),
    "easystar": dict(span=1.366, chord=0.205, inner=np.radians(4), outer=np.radians(8), inc=np.radians(2), xqc=0.020,
                     lt=0.55, St=0.045, it=np.radians(1.4), tau_a=0.35),
}
ALPHA0 = np.radians(-4)


def read_code(path="wingonly.csv"):
    out = {}
    for name, key, w, a in csv.reader(open(path)):
        if key.startswith("panel"):
            continue
        out.setdefault(name, {})[key] = (float(w), float(a))
    return out


def build(g, nc, sub, tail=False, tail_dz=0.0):
    L = Lattice()
    edges, labels = model_edges(g["span"], g["inner"], g["outer"], sub=sub)
    L.add_surface(g["xqc"], g["chord"], edges, [g["inc"] - ALPHA0] * (len(edges) - 1), nc, "wing", labels)
    if tail:
        bt = np.sqrt(g["St"] * 4.0); ct = bt / 4.0
        nt = 16
        te = [(-bt / 2 + bt * k / nt, tail_dz) for k in range(nt + 1)]
        L.add_surface(-g["lt"], ct, te, [g["it"]] * nt, nc, "tail")
    return L.finish()


def analyse(name, code, nc=4, sub=4):
    g = AIRFRAMES[name]
    b, c = g["span"], g["chord"]; S = b * c; AR = b / c
    V = code[name]["V"][0]; a0 = np.radians(code[name]["alpha_deg"][0])
    L = build(g, nc, sub)
    h = np.radians(0.5)
    base = coefs(L.solve(V, a0), V, S, b, c, a0)
    up_ = coefs(L.solve(V, a0 + h), V, S, b, c, a0 + h); dn = coefs(L.solve(V, a0 - h), V, S, b, c, a0 - h)
    CLa = (up_["CL"] - dn["CL"]) / (2 * h)
    strip_slope = 2 * np.pi / (1 + 2 / AR)
    helmbold = 2 * np.pi * AR / (2 + np.sqrt(AR * AR + 4))
    print(f"\n=== {name}: wing alone, lattice {nc} chordwise x {12*sub} spanwise, V = {V:.3f} m/s, alpha_body = {np.degrees(a0):.3f} deg ===")
    print(f"AR (developed) = {AR:.3f}")
    print(f"lift slope per rad: lattice {CLa:.4f} | code section formula 2pi/(1+2/AR) = {strip_slope:.4f} | code wing-only CLa (probe) {code[name]['CLa'][0]:.4f} | Helmbold {helmbold:.4f}")
    print(f"  code / lattice = {code[name]['CLa'][0]/CLa:.3f}")
    e = base["CL"] ** 2 / (np.pi * AR * base["CD"])
    print(f"lattice at this alpha: CL = {base['CL']:.4f} (code wing-only {code[name]['CL'][0]:.4f}), induced CD = {base['CD']:.5f}, span efficiency e = {e:.3f} (code uses 0.85 including viscous part)")

    # Span loading by model strip at the same total CL.
    res = L.solve(V, a0)
    q = 0.5 * RHO * V * V
    lift = -(res["Fbound"][:, 2] * np.cos(a0) - res["Fbound"][:, 0] * np.sin(a0))
    print("span loading cl_local/CL_wing by model panel (root -> tip), lattice; the code has 1.000 on all six (times cos(dihedral)):")
    row = []
    for i in range(6):
        m = L.strip == f"R{i}"
        area = (L.width[m] * L.chord[m]).sum() / nc
        row.append(lift[m].sum() / (q * area) / base["CL"])
    print("  " + "  ".join(f"{x:.3f}" for x in row))
    print(f"  root panel / tip panel = {row[0]/row[5]:.2f}; the lattice wing reaches a section cl of 1.0x at the root when CL_wing = {1/row[0]:.3f} x that value")

    def d_beta():
        hb = np.radians(1.0)
        p = coefs(L.solve(V, a0, beta=hb), V, S, b, c, a0); m = coefs(L.solve(V, a0, beta=-hb), V, S, b, c, a0)
        return {k: (p[k] - m[k]) / (2 * hb) for k in p}

    def d_rate(axis):
        w = 0.05 * 2 * V / b
        om = [0, 0, 0]; om[axis] = w
        p = coefs(L.solve(V, a0, omega=om), V, S, b, c, a0)
        om[axis] = -w
        m = coefs(L.solve(V, a0, omega=om), V, S, b, c, a0)
        return {k: (p[k] - m[k]) / (2 * 0.05) for k in p}

    db, dp, dr = d_beta(), d_rate(0), d_rate(2)
    rows = [("Clb (dihedral effect)", db["Cl"], code[name]["Clb"][0]),
            ("Clp (roll damping)", dp["Cl"], code[name]["Clp"][0]),
            ("Clr (roll due to yaw rate)", dr["Cl"], code[name]["Clr"][0]),
            ("Cnp (yaw due to roll rate)", dp["Cn"], code[name]["Cnp"][0]),
            ("Cnr wing (lattice: induced part only)", dr["Cn"], code[name]["Cnr"][0]),
            ("Cnb wing", db["Cn"], code[name]["Cnb"][0]),
            ("CYb wing", db["CY"], code[name]["CYb"][0])]
    out = {"CLa": CLa, "e": e, "loading": row}
    if g["tau_a"] > 0:
        dth = np.zeros(len(L.theta))
        for i in (3, 4, 5):
            dth[L.strip == f"L{i}"] = +g["tau_a"]
            dth[L.strip == f"R{i}"] = -g["tau_a"]
        hd = np.radians(1.0)
        p = coefs(L.solve(V, a0, dtheta=dth * hd), V, S, b, c, a0); m = coefs(L.solve(V, a0, dtheta=-dth * hd), V, S, b, c, a0)
        rows.append(("Clda (aileron, same 0.35 angle shift)", (p["Cl"] - m["Cl"]) / (2 * hd), code[name]["Clda"][0]))
        rows.append(("Cnda (adverse yaw)", (p["Cn"] - m["Cn"]) / (2 * hd), code[name]["Cnda"][0]))
    print(f"  {'derivative (wing alone, per rad)':42s} {'lattice':>9s} {'code':>9s} {'code/lattice':>13s}")
    for label, lat, cod in rows:
        print(f"  {label:42s} {lat:9.4f} {cod:9.4f} {cod/lat if abs(lat) > 1e-9 else float('nan'):13.2f}")
        out[label.split()[0]] = (lat, cod)

    # Downwash at the tail from the wing alone.
    bt = np.sqrt(g["St"] * 4.0)
    ys = np.linspace(-bt / 2, bt / 2, 41)[1::2]
    print(f"downwash of the wing at the tail quarter chord (x = -{g['lt']} m), mean over the tail span {bt:.3f} m ({bt/b*100:.0f}% of the wing span):")
    code_slope = 2 * code[name]["CLa"][0] / (np.pi * AR)
    for dz in (-0.3 * c, -0.15 * c, 0.0, 0.15 * c, 0.3 * c):
        eps = []
        for al in (a0 - h, a0 + h):
            r = L.solve(V, al)
            P = np.stack([np.full_like(ys, -g["lt"]), ys, np.full_like(ys, dz)], axis=1)
            vi = np.einsum("ijk,j->ik", L.influence(P, r["d"]), r["gamma"])
            eL = np.array([np.sin(al), 0, -np.cos(al)])
            eps.append(np.mean(-vi @ eL) / V)
        de = (eps[1] - eps[0]) / (2 * h)
        print(f"  tail {dz/c:+.2f} c {'below' if dz > 0 else 'above' if dz < 0 else 'in   '} the wing plane: d(eps)/d(alpha) = {de:.3f}   eps at trim = {np.degrees(0.5*(eps[0]+eps[1])):.2f} deg")
        if dz == 0.0:
            out["deda"] = de
    print(f"  code: eps = 2 CL/(pi AR) -> d(eps)/d(alpha) = 2 CLa_wing/(pi AR) = {code_slope:.3f}, eps at trim = {np.degrees(2*code[name]['CL'][0]/(np.pi*AR)):.2f} deg")

    # Wing + tail neutral point.
    for dz in (0.0, 0.15 * c):
        L2 = build(g, nc, sub, tail=True, tail_dz=dz)
        p = coefs(L2.solve(V, a0 + h), V, S, b, c, a0 + h); m = coefs(L2.solve(V, a0 - h), V, S, b, c, a0 - h)
        sm = -(p["Cm"] - m["Cm"]) / (p["CL"] - m["CL"])
        print(f"wing + tail lattice (tail {dz/c:+.2f} c): CLa = {(p['CL']-m['CL'])/(2*h):.4f}, static margin = {sm:.4f} c (code: {-code[name]['Cma'][1]/code[name]['CLa'][1]:.4f} c), neutral point {sm + g['xqc']/c:.4f} c behind the wing quarter chord")
        if dz == 0.0:
            out["sm"] = sm
    # Tail alone slope.
    Lt = Lattice()
    ct = bt / 4
    Lt.add_surface(-g["lt"], ct, [(-bt / 2 + bt * k / 16, 0.0) for k in range(17)], [0.0] * 16, nc, "tail")
    Lt.finish()
    St = g["St"]
    p = Lt.solve(V, h)["F"].sum(axis=0); m = Lt.solve(V, -h)["F"].sum(axis=0)
    at = -((p[2] - m[2])) / (2 * h) / (0.5 * RHO * V * V * St)
    print(f"tail alone (AR 4): lattice slope {at:.3f} /rad, code {2*np.pi/(1+2/4):.3f} /rad, ratio code/lattice {2*np.pi/(1+2/4)/at:.3f}")
    return out


def validate():
    print("=== validation of the lattice against known results ===")
    for AR in (4.0, 6.0, 8.0):
        b = AR; c = 1.0
        L = Lattice()
        n = 48
        L.add_surface(0.0, c, [(-b / 2 + b * k / n, 0.0) for k in range(n + 1)], [0.0] * n, 4, "w")
        L.finish()
        h = np.radians(1)
        p = coefs(L.solve(1.0, h), 1.0, b * c, b, c, h); m = coefs(L.solve(1.0, -h), 1.0, b * c, b, c, -h)
        CLa = (p["CL"] - m["CL"]) / (2 * h)
        e = p["CL"] ** 2 / (np.pi * AR * p["CD"])
        w = 0.05 * 2 / b
        rp = coefs(L.solve(1.0, 0.0, omega=[w, 0, 0]), 1.0, b * c, b, c, 0.0)
        rm = coefs(L.solve(1.0, 0.0, omega=[-w, 0, 0]), 1.0, b * c, b, c, 0.0)
        Clp = (rp["Cl"] - rm["Cl"]) / 0.1
        helm = 2 * np.pi * AR / (2 + np.sqrt(AR * AR + 4))
        al = np.radians(5); hb = np.radians(1)
        clb = {}
        for flag in (False, True):
            L.leg_forces = flag
            bp = coefs(L.solve(1.0, al, beta=hb), 1.0, b * c, b, c, al); bm = coefs(L.solve(1.0, al, beta=-hb), 1.0, b * c, b, c, al)
            clb[flag] = (bp["Cl"] - bm["Cl"]) / (2 * hb) / coefs(L.solve(1.0, al), 1.0, b * c, b, c, al)["CL"]
        print(f"   flat wing in sideslip, Clb/CL per rad: bound segments only {clb[False]:+.4f}, with chordwise legs {clb[True]:+.4f}; -0.75/AR = {-0.75/AR:+.4f}")
        print(f"flat rectangular wing AR {AR:.0f}: CLa = {CLa:.3f} (Helmbold {helm:.3f}), e = {e:.3f}, Clp = {Clp:.3f}, strip value -a/6 with a = 2pi/(1+2/AR): {-2*np.pi/(1+2/AR)/6:.3f}")


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    validate()
    code = read_code()
    for nm in ("50cm", "easystar"):
        analyse(nm, code)
    if len(sys.argv) > 1 and sys.argv[1] == "conv":
        print("\n=== convergence: 50cm with 2x8 and 6x6 lattices ===")
        analyse("50cm", code, nc=2, sub=2)
        analyse("50cm", code, nc=6, sub=6)
