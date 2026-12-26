#!/usr/bin/env python3
"""How static thrust T0 and zero-thrust speed V0 of an ungoverned electric drive scale with battery voltage.

Propeller: T = rho n^2 D^4 CT(J), Q = rho n^2 D^5 CQ(J), J = V/(nD); thrust is zero at a fixed advance ratio J0,
so V0 = J0 * D * n(at J0).  Torque coefficient at J0 is a share g of the static one (0.3 to 0.6 for small props).
Motor (permanent magnet, full duty): torque = Kt (U - n/Kv) / R, friction ignored.
With x = n / (Kv U_full) and s = U / U_full:   lam * g * x^2 = s - x,   lam fixed by x_s = static speed / no-load speed.
Thrust at J = 0 goes with x^2; V0 goes with x at J0.
"""
import math
def x_of(lam_g, s):
    return (-1 + math.sqrt(1 + 4 * lam_g * s)) / (2 * lam_g)
print("x_static  g(J0)  U ratio |  T0 ratio   V0 ratio   | ideal (n ~ U): T0, V0")
for xs in (0.65, 0.75, 0.85):
    lam = (1 - xs) / xs ** 2
    for g in (0.3, 0.5):
        for s in (0.80, 0.83, 0.86):
            t0 = (x_of(lam, s) / x_of(lam, 1)) ** 2
            v0 = x_of(lam * g, s) / x_of(lam * g, 1)
            print(f"  {xs:.2f}     {g:.1f}    {s:.2f}   |   {t0:.3f}      {v0:.3f}     |   {s*s:.3f}  {s:.3f}")
