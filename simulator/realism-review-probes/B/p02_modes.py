# Eigenvalues and eigenvectors of the five modes, gliding and at cruise power, both airframes.
import math, numpy as np
from glib import *
np.set_printoptions(precision=4, suppress=True, linewidth=160)

def show(m, x, ctrl, label):
    V = math.hypot(x[0], x[2])
    print(f"\n=== {m.name}: {label}: V={V:.3f} m/s, alpha_body={math.degrees(math.atan2(x[2], x[0])):.2f} deg, "
          f"theta={math.degrees(x[7]):.2f} deg, elevator={math.degrees(ctrl[0]):.3f} deg, throttle={ctrl[2]:.3f}")
    c = classify(m, x, ctrl)
    print(f"  lon/lat coupling terms of the Jacobian (max abs): {c['coupling']:.2e}")
    sp, ph = c["short_period"], c["phugoid"]
    print("  short period:", fmt(sp[0]) if abs(sp[0].imag) > 0 else "two real roots: " + fmt(sp[0]) + " | " + fmt(sp[1]))
    print("  phugoid     :", fmt(ph[0]) if abs(ph[0].imag) > 0 else "two real roots: " + fmt(ph[0]) + " | " + fmt(ph[1]))
    if "roll" in c:
        print("  roll        :", fmt(c["roll"]))
        print("  Dutch roll  :", fmt(c["dutch_roll"][0]))
        print("  spiral      :", fmt(c["spiral"]))
    else:
        print("  lateral roots (non-classical):", c["lat_raw"])
    # eigenvectors, normalised: longitudinal by theta, lateral by phi; velocities divided by V (so u/V, alpha=w/V, beta=v/V)
    def norm_lon(v):
        v = v / v[3]
        return f"u/V={v[0]/V:.3f}  alpha={v[1]/V:.3f}  q={v[2]:.3f} 1/s  theta=1"
    def norm_lat(v):
        v = v / v[3]
        return f"beta={v[0]/V:.3f}  p={v[1]:.3f} 1/s  r={v[2]:.3f} 1/s  phi=1"
    lv = c["lon_vec"]
    print("   eigvec short period:", norm_lon(lv[:, 0]))
    print("   eigvec phugoid     :", norm_lon(lv[:, 2]))
    if "roll" in c:
        for k in ("roll", "dutch_roll", "spiral"):
            print(f"   eigvec {k:11s}:", norm_lat(c["lat_vec"][k]))
    # standard approximations
    gamma = x[7] - math.atan2(x[2], x[0])
    xd = None
    return c

for which, vc, name in ((0, 6.4, "50cm"), (1, 8.4, "EasyStar")):
    m = Model(which)
    x = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    cg = show(m, x, (0, 0, 0, 0), "glide, controls neutral")
    V = math.hypot(x[0], x[2]); gamma = x[7] - math.atan2(x[2], x[0]); LD = -1 / math.tan(gamma)
    print(f"  approximations: phugoid T=pi*sqrt(2)*V/g={math.pi*math.sqrt(2)*V/G:.3f} s, zeta=1/(sqrt2 L/D)={1/(math.sqrt(2)*LD):.4f} (L/D={LD:.2f})")
    xl, cl = trim_speed(m, vc, 0.0)
    cc = show(m, xl, cl, f"level at controller cruise speed {vc} m/s")
    D = m.cfg["mass"] * G / 1.0
    # level at trim (neutral elevator) with power
    r = trim_speed(m, V, 0.0)
    print(f"  level flight at the neutral-elevator glide speed needs throttle={r[1][2]:.3f}, elevator={math.degrees(r[1][0]):.3f} deg")
    np.save(f"A_{name}_glide.npy", cg["A"]); np.save(f"A_{name}_cruise.npy", cc["A"])
    print("  Jacobian (glide), state order u v w p q r phi theta:")
    print(cg["A"])
