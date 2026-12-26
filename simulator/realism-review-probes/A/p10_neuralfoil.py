#!/usr/bin/env python3
"""p10: section polars from NeuralFoil (a neural surrogate of XFoil; Sharpe 2023) for three
candidate sections at the two flight Reynolds numbers. This is a COMPUTED cross-check, not a
measurement: XFoil-class methods are known to be least reliable below Re ~ 60 000 and past the
stall. Run with ext/venv/bin/python."""
import os
os.environ["OMP_NUM_THREADS"] = "1"; os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
import aerosandbox as asb
import neuralfoil as nf

def plate(camber, thickness, n=80):
    """Thin plate with a circular-arc-like (parabolic) camber line and rounded ends."""
    x = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
    yc = 4 * camber * x * (1 - x)
    t = thickness * np.sqrt(np.clip(np.minimum(x, 1 - x) / 0.02, 0, 1)) / 2  # rounded over 2% chord
    upper = np.stack([x[::-1], (yc + t)[::-1]], axis=1)
    lower = np.stack([x[1:], (yc - t)[1:]], axis=1)
    return asb.Airfoil(name=f"plate c{camber} t{thickness}", coordinates=np.concatenate([upper, lower]))

sections = {
    "flat plate, 3% thick": plate(0.0, 0.03),
    "cambered plate, 4% camber, 3% thick": plate(0.04, 0.03),
    "Clark Y (11.7% thick, flat-bottomed)": asb.Airfoil("clarky"),
}
alphas = np.arange(-8, 20.01, 0.5)
for name, af in sections.items():
    for Re in (44e3, 113e3):
        r = nf.get_aero_from_airfoil(af, alpha=alphas, Re=Re, model_size="xlarge", n_crit=9.0)
        cl, cd, cm, conf = (np.array(r[k]).flatten() for k in ("CL", "CD", "CM", "analysis_confidence"))
        lin = (alphas >= -2) & (alphas <= 4)
        slope, icpt = np.polyfit(np.radians(alphas[lin]), cl[lin], 1)
        a0 = -icpt / slope
        imax = int(np.argmax(cl))
        i_cdmin = int(np.argmin(cd))
        def at(cl_target):
            j = int(np.argmin(np.abs(cl[:imax + 1] - cl_target)))
            return alphas[j], cd[j], cm[j], conf[j]
        print(f"{name:38s} Re {Re:7.0f}: slope {slope:5.2f}/rad, alpha0 {np.degrees(a0):+5.2f} deg, clmax {cl[imax]:.2f} at {alphas[imax]:.1f} deg, "
              f"cl 3 deg past it {cl[min(imax+6, len(cl)-1)]:.2f}, cd_min {cd[i_cdmin]:.4f} (cl {cl[i_cdmin]:.2f}), "
              f"cd at cl 0.7: {at(0.7)[1]:.4f}, cd at cl 0.9: {at(0.9)[1]:.4f}, cm(c/4) at cl 0.7: {at(0.7)[2]:+.3f}, confidence at cl 0.7: {at(0.7)[3]:.2f}")
print()
print("model wing 'section' for comparison (2D equivalents): slope 2 pi = 6.28/rad before the finite-wing factor, alpha0 -4.00 deg, cm -0.080,")
print("  cd0 0.0299 at Re 44k and 0.0186 at Re 113k, constant with cl until the stall; wing CLmax 0.95 / 1.00; cl 3 deg past the stall 0.45 / 0.41")
