# What the antisymmetric-circulation knob of aircraft_var.c does to the lateral derivatives and roots (glide trim).
# Note: libdynvar.so holds one global aircraft and one set of knobs, so each variant is applied just before use.
import math, numpy as np
from glib import *
for which, kappa in ((0, 0.63), (1, 0.69)):
    v = Variant(which)
    x0 = v.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    A0 = v.jacobian(x0, (0, 0, 0, 0)); B0 = v.control_matrix(x0, (0, 0, 0, 0))
    v.set_knobs(anti=kappa)
    x1 = v.trim_straight(guess=[x0[0], x0[2], x0[7]])
    A1 = v.jacobian(x1, (0, 0, 0, 0)); B1 = v.control_matrix(x1, (0, 0, 0, 0))
    print(f"{v.name}: factor {kappa} on the antisymmetric circulation; ratios variant/baseline: L_v {A1[3,1]/A0[3,1]:.3f}  L_p {A1[3,3]/A0[3,3]:.3f}  "
          f"L_r {A1[3,5]/A0[3,5]:.3f}  N_v {A1[5,1]/A0[5,1]:.3f}  N_p {A1[5,3]/A0[5,3]:.3f}  N_r {A1[5,5]/A0[5,5]:.3f}" + (f"  L_da {B1[3,3]/B0[3,3]:.3f}  N_da {B1[5,3]/B0[5,3]:.3f}" if which == 1 else f"  L_dr {B1[3,1]/B0[3,1]:.3f}  N_dr {B1[5,1]/B0[5,1]:.3f}"))
    for tag, A in (("baseline", A0), ("variant ", A1)):
        lam = sorted(np.linalg.eigvals(A[np.ix_(LAT, LAT)]), key=lambda z: -abs(z))
        print(f"   {tag}: " + "   ".join(fmt(z).split("  wn")[0].strip() if abs(z.imag) < 1e-9 else f"{z.real:+.3f}±{abs(z.imag):.3f}j" for z in lam))
    # at level cruise
    v.set_knobs(anti=1.0)
    vc = 6.4 if which == 0 else 8.4
    xc, cc = trim_speed(v, vc, 0.0)
    s0 = min((z.real for z in np.linalg.eigvals(v.jacobian(xc, cc)[np.ix_(LAT, LAT)]) if abs(z.imag) < 1e-9), key=abs)
    v.set_knobs(anti=kappa)
    xc, cc = trim_speed(v, vc, 0.0)
    s1 = min((z.real for z in np.linalg.eigvals(v.jacobian(xc, cc)[np.ix_(LAT, LAT)]) if abs(z.imag) < 1e-9), key=abs)
    print(f"   spiral root at level cruise {vc} m/s: baseline {s0:+.4f}/s, variant {s1:+.4f}/s")
