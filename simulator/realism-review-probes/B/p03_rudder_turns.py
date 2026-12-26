# Steady states with fixed rudder, motor off (the supervisor's fallback, D1): continuation in rudder angle.
# Steady helical flight is an equilibrium of the 8 states (u,v,w,p,q,r,phi,theta).
import math, sys, numpy as np
from glib import *

def branch(m, ctrl_of, values, x0, quiet=False):
    rows = []
    x = np.array(x0, float)
    for val in values:
        ctrl = ctrl_of(val)
        xn = m.trim_general(ctrl, x)
        if xn is None:
            if not quiet: print(f"  {val:7.3f}: no equilibrium found from the previous one (branch ends / fold)")
            break
        x = xn
        A = m.jacobian(x, ctrl)
        lam = np.linalg.eigvals(A)
        V = float(np.linalg.norm(x[0:3]))
        # earth-axis sink rate and turn rate
        phi, th = x[6], x[7]
        sink = -x[0] * math.sin(th) + x[1] * math.sin(phi) * math.cos(th) + x[2] * math.cos(phi) * math.cos(th)
        psidot = (x[4] * math.sin(phi) + x[5] * math.cos(phi)) / math.cos(th)
        radius = math.sqrt(max(V * V - sink * sink, 0)) / abs(psidot) if abs(psidot) > 1e-9 else float("inf")
        worst = lam[np.argmax(lam.real)]
        rows.append((val, x.copy(), V, sink, psidot, radius, worst, lam))
        if not quiet:
            beta = math.degrees(math.asin(x[1] / V)); alpha = math.degrees(math.atan2(x[2], x[0]))
            print(f"  {val:7.3f}: bank={math.degrees(phi):7.2f} deg  pitch={math.degrees(th):7.2f}  V={V:6.3f}  sink={sink:6.3f}  "
                  f"beta={beta:6.2f}  alpha={alpha:5.2f}  turn={math.degrees(psidot):7.2f} deg/s  R={radius:7.2f} m  "
                  f"least stable root={worst.real:+.4f}{worst.imag:+.3f}j")
    return rows

if __name__ == "__main__":
    for which in (0, 1):
        m = Model(which)
        x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
        print(f"\n{m.name}: rudder sweep, elevator neutral, motor off (rudder in deg)")
        vals = [0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2, 2.25, 2.5, 2.75, 3, 3.25, 3.5, 3.75, 4, 4.5, 5, 6, 8, 10, 15, 20, 25]
        branch(m, lambda d: (0, math.radians(d), 0, 0), vals, x0)
