# Leads 1 and 2: apparent mass, downwash lag and lift build-up, applied to the linearised model (glide trim).
# E xdot = A x  with E holding the acceleration derivatives; lift lag as one extra state per axis (R.T. Jones' indicial
# approximation, coefficients quoted from memory: AR 3: 1-0.283 exp(-0.540 s); AR 6: 1-0.361 exp(-0.381 s), s in semichords).
import math, numpy as np
from glib import *

def strip_added_mass(b, c):
    return RHO * math.pi * c * c * b / 4

for which in (0, 1):
    m = Model(which)
    cfg = m.cfg
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    V = math.hypot(x0[0], x0[2]); u0 = x0[0]
    A = m.jacobian(x0, (0, 0, 0, 0))
    b, c, mass = cfg["span"], cfg["chord"], cfg["mass"]
    Ixx, Iyy, Izz = cfg["Ixx"], cfg["Iyy"], cfg["Izz"]
    AR = b / c
    lt = cfg["tail_arm"]
    St, Sv = cfg["horizontal_tail_area"], cfg["vertical_tail_area"]
    bt, ct = math.sqrt(St * 4.0), math.sqrt(St / 4.0)
    bv, cv = math.sqrt(Sv * 1.8), math.sqrt(Sv / 1.8)
    mw, mt, mv = strip_added_mass(b, c), strip_added_mass(bt, ct), strip_added_mass(bv, cv)
    Ia_roll = RHO * math.pi * c * c * b ** 3 / 48
    print(f"\n===== {m.name}: V={V:.3f} m/s")
    print(f"  apparent mass (strip, no finite-span reduction): wing {mw*1000:.2f} g = {100*mw/mass:.1f}% of mass; "
          f"horizontal tail {mt*1000:.3f} g; fin {mv*1000:.3f} g")
    print(f"  apparent roll inertia rho*pi*c^2*b^3/48 = {Ia_roll:.3e} kg m2 = {100*Ia_roll/Ixx:.1f}% of Ixx")
    print(f"  apparent pitch inertia from the tail, m_t*l_t^2 = {mt*lt*lt:.3e} kg m2 = {100*mt*lt*lt/Iyy:.1f}% of Iyy; "
          f"wing about its mid-chord rho*pi*c^4*b/128 = {RHO*math.pi*c**4*b/128:.2e}")
    print(f"  apparent yaw inertia from the fin, m_v*l_t^2 = {mv*lt*lt:.3e} kg m2 = {100*mv*lt*lt/Izz:.1f}% of Izz")
    kr = AR / math.sqrt(1 + AR * AR)
    print(f"  finite-span factor on the wing's apparent mass, AR/sqrt(1+AR^2) = {kr:.3f} (formula from memory)")

    # reduced frequencies of the modes
    c5 = classify(m, x0, (0, 0, 0, 0))
    for name, lam, chord in (("short period", c5["short_period"][0], c), ("roll", c5["roll"], c), ("Dutch roll (fin chord)", c5["dutch_roll"][0], cv),
                             ("Dutch roll (wing chord)", c5["dutch_roll"][0], c), ("phugoid", c5["phugoid"][0], c)):
        k = abs(lam) * chord / (2 * V)
        print(f"  reduced frequency |lambda| c/(2V), {name:24s}: {k:.3f}   (chords travelled in 1/|lambda|: {V/abs(lam)/chord:.1f})")

    # --- longitudinal with apparent mass and downwash lag
    Alon = A[np.ix_(LON, LON)].copy()         # u w q theta
    def eig_lon(E):
        return np.linalg.eigvals(np.linalg.solve(E, Alon))
    def report(tag, lam):
        lam = sorted(lam, key=lambda z: -abs(z))
        sp, ph = lam[0], lam[2]
        d1, d2 = describe(sp), describe(ph)
        s1 = f"wn={d1['wn']:.2f} rad/s zeta={d1['zeta']:.3f}" if d1["kind"] == "osc" else f"real {lam[0].real:.1f}, {lam[1].real:.1f}"
        print(f"  {tag:58s} short period {s1};  phugoid T={d2['period']:.3f} s zeta={d2['zeta']:.3f}")
    E0 = np.eye(4)
    report("baseline (quasi-steady, as coded)", eig_lon(E0))
    xmid = cfg["wing_ahead_of_cg"] - 0.25 * c      # wing mid-chord, forward positive
    xt = -lt - 0.25 * ct
    E = np.eye(4)
    E[1, 1] += (mw + mt) / mass
    E[1, 2] += (-mw * xmid - mt * xt) / mass
    E[2, 1] += (-mw * xmid - mt * xt) / Iyy
    E[2, 2] += (mw * xmid ** 2 + mt * xt ** 2 + RHO * math.pi * c ** 4 * b / 128) / Iyy
    report("with apparent mass (wing and tail, strip values)", eig_lon(E))
    # downwash lag: tail angle of attack += (d eps/d alpha) * (lt/V) * alpha_dot
    a_w = 2 * math.pi / (1 + 2 / AR); a_t = 2 * math.pi / (1 + 2 / 4.0)
    deps = 2 * a_w / (math.pi * AR)
    qbar = 0.5 * RHO * V * V
    Zwdot = -qbar * St * a_t * deps * lt / V ** 2 / mass
    Mwdot = -qbar * St * a_t * deps * lt * lt / V ** 2 / Iyy
    E2 = np.eye(4); E2[1, 1] -= Zwdot; E2[2, 1] -= Mwdot
    print(f"  downwash lag: d eps/d alpha = {deps:.3f}, lag l_t/V = {lt/V*1000:.0f} ms, M_wdot = {Mwdot:.3f} 1/m (Cm_alphadot = {Mwdot*V*Iyy/(qbar*b*c*c)*2*V/c:.2f}), Z_wdot = {Zwdot:.4f}")
    report("with downwash lag only", eig_lon(E2))
    E3 = E.copy(); E3[1, 1] -= Zwdot; E3[2, 1] -= Mwdot
    report("with apparent mass and downwash lag", eig_lon(E3))
    # lift build-up: alpha-dependent force lags; one state z following w
    if AR < 5.5:
        A1, b1 = 0.32, 0.46      # between Jones' AR 3 and AR 6
    else:
        A1, b1 = 0.361, 0.381
    Tw = c / (2 * V * b1)
    print(f"  lift build-up: share {A1:.2f} of the lift follows with time constant c/(2 V b1) = {Tw*1000:.1f} ms")
    def with_lag(E):
        n = 5
        M = np.zeros((n, n)); EE = np.eye(n); EE[:4, :4] = E
        M[:4, :4] = Alon
        # move share A1 of the w-columns of the force rows (u,w,q rows) to the lag state
        for r in (0, 1, 2):
            aero_w = Alon[r, 1]
            M[r, 1] -= A1 * aero_w
            M[r, 4] += A1 * aero_w
        M[4, 1] = 1 / Tw; M[4, 4] = -1 / Tw
        lam = np.linalg.eigvals(np.linalg.solve(EE, M))
        return lam
    lam = with_lag(E3)
    lam_s = sorted(lam, key=lambda z: -abs(z))
    print("  with apparent mass, downwash lag and lift build-up: roots " + "  ".join(f"{z.real:+.2f}{z.imag:+.2f}j" for z in lam_s))
    osc = [z for z in lam_s if abs(z.imag) > 1e-6 and abs(z) > 5]
    if osc:
        d = describe(osc[0]); print(f"     -> fastest oscillatory pair: wn={d['wn']:.2f} rad/s, zeta={d['zeta']:.3f}")
    ph = [z for z in lam_s if abs(z.imag) > 1e-6 and abs(z) < 5]
    if ph:
        d = describe(ph[0]); print(f"     -> phugoid: T={d['period']:.3f} s, zeta={d['zeta']:.3f}")

    # --- roll mode
    Lp = A[3, 3]
    print(f"  roll mode: L_p = {Lp:.2f} 1/s -> tau = {-1000/Lp:.1f} ms (as coded)")
    kappa = 0.63 if which == 0 else 0.69
    for tag, lp, inertia_factor in (("apparent roll inertia only", Lp, Ixx / (Ixx + Ia_roll)),
                                    (f"lifting-line roll damping (x{kappa}) only", Lp * kappa, 1.0),
                                    (f"both", Lp * kappa, Ixx / (Ixx + Ia_roll))):
        lpe = lp * inertia_factor
        M2 = np.array([[(1 - A1) * lpe, A1 * lpe], [1 / Tw, -1 / Tw]])
        lam2 = np.linalg.eigvals(M2)
        print(f"     {tag:42s}: tau = {-1000/lpe:.1f} ms; with lift build-up added: roots " + ", ".join(f"{z.real:+.1f}{z.imag:+.1f}j" for z in lam2)
              + (f" -> dominant tau = {-1000/max(z.real for z in lam2):.1f} ms" if all(abs(z.imag) < 1e-9 for z in lam2) else f" -> wn={abs(lam2[0]):.1f} rad/s, zeta={-lam2[0].real/abs(lam2[0]):.2f}"))
    # --- lateral with fin apparent mass: negligible check
    Alat = A[np.ix_(LAT, LAT)].copy()
    El = np.eye(4); El[1, 1] += Ia_roll / Ixx; El[2, 2] += mv * lt * lt / Izz; El[0, 0] += mv / mass
    l0 = np.linalg.eigvals(Alat); l1 = np.linalg.eigvals(np.linalg.solve(El, Alat))
    f = lambda L: "  ".join(f"{z.real:+.3f}{z.imag:+.3f}j" for z in sorted(L, key=lambda z: -abs(z)))
    print(f"  lateral roots as coded:            {f(l0)}")
    print(f"  lateral roots with apparent mass:  {f(l1)}")
    # gust response: heave time constant
    print(f"  heave: Z_w = {A[2,2]:.2f} 1/s -> the glider takes up a vertical gust in {-1000/A[2,2]:.0f} ms ({-V/A[2,2]:.2f} m of flight); "
          f"with the wing's apparent mass {-1000/(A[2,2]/(1+mw/mass)):.0f} ms. Gust model correlation time: 2 s.")
