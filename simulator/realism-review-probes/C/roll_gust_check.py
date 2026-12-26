# Probe C8: is the roll gust of MIL-F-8785C the right size for a 0.5 m and a 1.37 m wing?
# Independent estimate from the inertial subrange of surface-layer turbulence.
#   p_g = roll rate that gives the same rolling moment as the gust: p_g = (12/b^3) Int w(y) y dy  (constant chord, strip theory)
#   Var(p_g) = -(72/b^6) Int Int D(|y-y'|) y y' dy dy',  D(r) = (4/3) C2 eps^(2/3) r^(2/3)  (transverse structure function)
#   eps = u*^3/(kappa z) (neutral surface layer), u* = kappa W10/ln(10/z0), C2 = 2.0 (Kolmogorov constant, from memory, unverified)
# The pitch gust is treated the same way along the tail arm: q_g = (w(wing) - w(tail))/l_t.
import numpy as np
n = 2000
s = (np.arange(n) + 0.5) / n - 0.5
S, T = np.meshgrid(s, s)
I = (np.abs(S - T)**(2/3) * S * T).sum() / n**2
print(f"I = Int Int |s-t|^(2/3) s t ds dt over the unit span = {I:.5f}")
kappa, z0, C2 = 0.4, 0.03, 2.0
print("  W10   z     span   | sigma_p inertial subrange | sigma_p MIL-F-8785C | ratio | sigma_q (tail arm), deg/s")
for W10 in (2.0, 4.0):
    ustar = kappa * W10 / np.log(10 / z0)
    for z in (10.0, 30.0):
        eps = ustar**3 / (kappa * z)
        C = 4/3 * C2 * eps**(2/3)
        w20 = W10 * np.log(6.096 / z0) / np.log(10 / z0)
        sw, Lw = 0.1 * w20, z
        for b, lt in ((0.5, 0.25), (1.366, 0.55)):
            var = -72 * C * I * b**(-4/3)
            mil = sw * np.sqrt(0.8 * np.cbrt(np.pi * Lw / (4 * b)) * np.pi**2 / (8 * b * Lw))
            # pitch gust: longitudinal separation, w is transverse to it as well
            sq = np.sqrt(C * lt**(2/3)) / lt
            print(f"  {W10:.0f}    {z:3.0f} m  {b:5.3f}  |   {np.degrees(np.sqrt(var)):5.1f} deg/s             |   {np.degrees(mil):5.1f} deg/s        | {np.sqrt(var)/mil:4.2f}  |  {np.degrees(sq):5.1f}")
