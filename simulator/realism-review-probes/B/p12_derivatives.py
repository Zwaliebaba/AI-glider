# Non-dimensional stability and control derivatives of the model at glide trim, from the numerical Jacobian,
# with the classical mode approximations beside the exact roots.
import math, numpy as np
from glib import *
for which in (0, 1):
    m = Model(which); cfg = m.cfg
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    A = m.jacobian(x0, (0, 0, 0, 0)); B = m.control_matrix(x0, (0, 0, 0, 0))
    V = math.hypot(x0[0], x0[2]); qb = 0.5 * RHO * V * V
    S, b, c, mass = cfg["span"] * cfg["chord"], cfg["span"], cfg["chord"], cfg["mass"]
    Ixx, Iyy, Izz = cfg["Ixx"], cfg["Iyy"], cfg["Izz"]
    gam = x0[7] - math.atan2(x0[2], x0[0]); CL = mass * G * math.cos(gam) / (qb * S)
    print(f"\n===== {m.name}: V={V:.3f}, CL={CL:.3f}, AR={b/c:.3f}, wing loading {mass*G/S:.1f} N/m2 ({mass/S*1000/100:.2f} g/dm2), "
          f"mass ratio mu=2m/(rho S c)={2*mass/(RHO*S*c):.1f}, lateral mu_b=2m/(rho S b)={2*mass/(RHO*S*b):.2f}")
    print(f"  radii of gyration: kx/b={math.sqrt(Ixx/mass)/b:.3f}  ky/c={math.sqrt(Iyy/mass)/c:.3f}  ky/l_t={math.sqrt(Iyy/mass)/cfg['tail_arm']:.3f}  kz/b={math.sqrt(Izz/mass)/b:.3f}  (Ixx+Iyy)/Izz={(Ixx+Iyy)/Izz:.3f}")
    CLa_plus_CD = -A[2, 2] * mass * V / (qb * S)
    Cma = A[4, 2] * Iyy * V / (qb * S * c)
    Cmq = A[4, 4] * 2 * V * Iyy / (qb * S * c * c)
    Cmde = B[4, 0] * Iyy / (qb * S * c)
    print(f"  longitudinal: CL_alpha+CD={CLa_plus_CD:.3f}  Cm_alpha={Cma:.3f}  static margin={-Cma/CLa_plus_CD*100:.1f}% chord  Cm_q={Cmq:.2f}  Cm_de={Cmde:.3f} /rad"
          f"  manoeuvre margin={(-Cma/CLa_plus_CD - Cmq/(2*2*mass/(RHO*S*c)))*100:.1f}% chord")
    CYb = A[1, 1] * mass * V / (qb * S)
    Clb = A[3, 1] * Ixx * V / (qb * S * b); Cnb = A[5, 1] * Izz * V / (qb * S * b)
    Clp = A[3, 3] * 2 * V * Ixx / (qb * S * b * b); Cnp = A[5, 3] * 2 * V * Izz / (qb * S * b * b)
    Clr = A[3, 5] * 2 * V * Ixx / (qb * S * b * b); Cnr = A[5, 5] * 2 * V * Izz / (qb * S * b * b)
    Cldr = B[3, 1] * Ixx / (qb * S * b); Cndr = B[5, 1] * Izz / (qb * S * b)
    Clda = B[3, 3] * Ixx / (qb * S * b); Cnda = B[5, 3] * Izz / (qb * S * b)
    print(f"  lateral (body axes at trim, per rad): CY_beta={CYb:.3f}  Cl_beta={Clb:.4f}  Cn_beta={Cnb:.4f}  Cl_p={Clp:.3f}  Cn_p={Cnp:.4f}  Cl_r={Clr:.4f}  Cn_r={Cnr:.4f}")
    print(f"  controls per rad: Cl_dr={Cldr:.4f}  Cn_dr={Cndr:.4f}  Cl_da={Clda:.4f}  Cn_da={Cnda:.4f}")
    print(f"  textbook strip values for comparison: Cl_p=-a/6={-2*math.pi/(1+2/(b/c))/6:.3f}  Cl_r=CL/3 (strip, rectangular)={CL/3:.3f}  Cn_p=-CL/6..-CL/8={-CL/6:.3f}..{-CL/8:.3f}")
    # mode approximations
    Lb, Nb = A[3, 1] * V, A[5, 1] * V
    Lp, Np, Lr, Nr = A[3, 3], A[5, 3], A[3, 5], A[5, 5]
    lam = np.linalg.eigvals(A[np.ix_(LAT, LAT)])
    spiral_exact = min(lam, key=lambda z: abs(z)).real
    th0 = x0[7]
    # classical approximation, extended for a climbing or descending reference path (theta0)
    lam_s = (G / V) * ((Lb * Nr - Nb * Lr) * math.cos(th0) + (Lp * Nb - Lb * Np) * math.sin(th0)) / (Lp * Nb - Lb * Np)
    print(f"  spiral: exact root {spiral_exact:+.4f}/s; approximation (g/V)[(Lb Nr - Nb Lr) cos(th0) + (Lp Nb - Lb Np) sin(th0)]/(Lp Nb - Lb Np) = {lam_s:+.4f}/s")
    print(f"     terms: Lb*Nr={Lb*Nr:.1f}  Nb*Lr={Nb*Lr:.1f}  ratio (Lb Nr)/(Nb Lr)={Lb*Nr/(Nb*Lr):.3f}  (stable if > 1 in level flight); theta0={math.degrees(th0):.2f} deg")
    print(f"  roll: exact {max(lam, key=lambda z: abs(z)).real:.2f}/s, approximation L_p={Lp:.2f}/s")
    dr = [z for z in lam if abs(z.imag) > 1e-9][0]
    print(f"  Dutch roll: exact wn={abs(dr):.2f} zeta={-dr.real/abs(dr):.3f}; approximation wn=sqrt(N_beta)={math.sqrt(Nb):.2f}, zeta=-(Y_v+N_r)/(2wn)={-(A[1,1]+Nr)/(2*math.sqrt(Nb)):.3f}")
    Zw, Mw, Mq, Zu, Mu = A[2, 2], A[4, 2], A[4, 4], A[2, 0], A[4, 0]
    wsp2 = Zw * Mq - Mw * A[2, 4]
    print(f"  short period: exact wn={abs(np.linalg.eigvals(A[np.ix_(LON, LON)])).max():.2f}; approximation sqrt(Zw Mq - Mw (u0+Zq))={math.sqrt(wsp2):.2f}, of which stiffness -Mw u0 gives {100*(-Mw*A[2,4])/wsp2:.0f}% and damping product Zw Mq {100*Zw*Mq/wsp2:.0f}%")
    wph = math.sqrt(G * (Zu * Mw - Mu * Zw) / wsp2)
    print(f"  phugoid: exact T from modes; approximation with pitch damping: T={2*math.pi/wph:.3f} s; Lanchester T=pi sqrt2 V/g={math.pi*math.sqrt(2)*V/G:.3f} s; "
          f"ratio of periods sqrt(manoeuvre margin/static margin)={math.sqrt(wsp2/(-Mw*A[2,4])):.3f}")
