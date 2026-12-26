# Steady turns with the motor off at the controller's speed schedule V = cruise/sqrt(cos(bank)) (control.c):
# surfaces needed, sink, radius, sideslip, and the margin to the stall of the inner wing tip panel.
import math, numpy as np
from glib import *

def turn(m, bank_deg, V, guess, easystar):
    phi = math.radians(bank_deg)
    def f(z):
        if easystar:   # unknowns: u v w p q r theta de dr da ; extra equations: speed, zero sideslip
            x = [z[0], z[1], z[2], z[3], z[4], z[5], phi, z[6]]
            xd = m.rhs(x, (z[7], z[8], 0, z[9]))
            return np.append(xd, [math.sqrt(z[0] ** 2 + z[1] ** 2 + z[2] ** 2) - V, z[1]])
        x = [z[0], z[1], z[2], z[3], z[4], z[5], phi, z[6]]
        xd = m.rhs(x, (z[7], z[8], 0, 0))
        return np.append(xd, [math.sqrt(z[0] ** 2 + z[1] ** 2 + z[2] ** 2) - V])
    return newton(f, guess)

for which, vc in ((0, 6.4), (1, 8.4)):
    m = Model(which); cfg = m.cfg
    a = 2 * math.pi / (1 + 2 / (cfg["span"] / cfg["chord"]))
    a_stall = cfg["max_lift"] / a + math.radians(-4)
    x0, c0 = trim_speed(m, vc, throttle=0.0)
    z = [x0[0], 0, x0[2], 0, 0, 0, x0[7], c0[0], 0] + ([0] if which == 1 else [])
    print(f"\n===== {m.name}: gliding turns at V = {vc}/sqrt(cos bank), motor off")
    print("  bank   V      elevator  rudder " + ("aileron " if which else "") + " sink   radius  V^2/(g tan)  beta   turn rate  inner-tip alpha margin to CLmax  least stable root")
    for bank in (0, 10, 20, 30, 40, 45, 50, 60):
        V = vc / math.sqrt(math.cos(math.radians(bank)))
        zn = turn(m, bank, V, z, which == 1)
        if zn is None:
            print(f"  {bank:3d}   no steady turn found"); continue
        z = zn
        x = [z[0], z[1], z[2], z[3], z[4], z[5], math.radians(bank), z[6]]
        ctrl = (z[7], z[8], 0, z[9] if which == 1 else 0)
        phi, th = x[6], x[7]
        sink = -x[0] * math.sin(th) + x[1] * math.sin(phi) * math.cos(th) + x[2] * math.cos(phi) * math.cos(th)
        psidot = (x[4] * math.sin(phi) + x[5] * math.cos(phi)) / math.cos(th)
        R = math.sqrt(V * V - sink * sink) / psidot if abs(psidot) > 1e-9 else float("inf")
        # local alpha of each wing panel (as the model computes it), incl. aileron
        worst = 9
        for i in range(12):
            p = m.panel(i)
            loc = np.array(x[0:3]) + np.cross(np.array(x[3:6]), np.array(p[0:3]))
            al = math.atan2(-float(loc @ np.array(p[3:6])), loc[0]) + p[8]
            if i % 6 >= 3: al += (1 if p[1] < 0 else -1) * cfg["aileron_effectiveness"] * ctrl[3]
            worst = min(worst, math.degrees(a_stall - al))
        lam = np.linalg.eigvals(m.jacobian(x, ctrl)); w = lam[np.argmax(lam.real)]
        print(f"  {bank:3d}   {V:5.2f}   {math.degrees(ctrl[0]):6.2f}   {math.degrees(ctrl[1]):6.2f} " + (f" {math.degrees(ctrl[3]):6.2f} " if which else "") +
              f" {sink:5.2f}  {R:6.2f}   {V*V/(G*math.tan(math.radians(bank))) if bank else float('inf'):6.2f}      {math.degrees(math.asin(x[1]/V)):5.2f}   {math.degrees(psidot):6.1f} deg/s        {worst:5.2f} deg                {w.real:+.3f}{w.imag:+.2f}j")
