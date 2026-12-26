# Lead 4: spiral root and its sensitivity to each lateral derivative (matrix level: one derivative scaled by +-25%),
# in the glide (the fallback case), at level cruise and in the full-throttle climb.
import math, numpy as np
from glib import *

def spiral(Alat):
    lam = np.linalg.eigvals(Alat)
    real = [z.real for z in lam if abs(z.imag) < 1e-9]
    return min(real, key=abs) if real else float("nan")

names = {(1, 0): "L_beta (dihedral effect)", (2, 0): "N_beta (weathercock, fin)", (2, 2): "N_r (yaw damping)", (1, 2): "L_r (roll due to yaw rate)",
         (1, 1): "L_p (roll damping)", (2, 1): "N_p", (0, 0): "Y_beta (side force)"}
for which in (0, 1):
    m = Model(which)
    g = [6.0 if which == 0 else 8.0, 0.3, -0.1]
    x_glide = m.trim_straight(guess=g)
    vc = 6.4 if which == 0 else 8.4
    x_cruise, c_cruise = trim_speed(m, vc, 0.0)
    x_climb = m.trim_straight(throttle=1.0, guess=[x_glide[0], x_glide[2], 0.3])
    cases = [("glide, motor off", x_glide, (0, 0, 0, 0)), (f"level at {vc} m/s", x_cruise, c_cruise), ("full-throttle climb", x_climb, (0, 0, 1, 0))]
    print(f"\n===== {m.name}")
    for label, x, ctrl in cases:
        A = m.jacobian(x, ctrl); Al = A[np.ix_(LAT, LAT)]
        V = math.hypot(x[0], x[2]); s0 = spiral(Al)
        desc = f"time constant {-1/s0:.2f} s (stable)" if s0 < 0 else f"time to double {math.log(2)/s0:.2f} s (unstable)"
        print(f"  {label}: V={V:.2f} m/s, pitch {math.degrees(x[7]):.1f} deg: spiral root {s0:+.4f}/s, {desc}")
        for (i, j), nm in names.items():
            out = []
            for f in (0.75, 1.25):
                B = Al.copy(); B[i, j] *= f
                out.append(spiral(B))
            print(f"       {nm:28s} x0.75: {out[0]:+.4f}/s   x1.25: {out[1]:+.4f}/s")
        # all antisymmetric wing loadings together (lifting line): L_beta, L_p, L_r scaled
        kappa = 0.63 if which == 0 else 0.69
        B = Al.copy(); B[1, 0] *= kappa; B[1, 1] *= kappa; B[1, 2] *= kappa
        print(f"       L_beta, L_p and L_r together x{kappa} (lifting line): {spiral(B):+.4f}/s")
