# Power effects the model leaves out, as trim changes: (a) thrust line above the cg (EasyStar's pod), (b) propeller torque.
import math, numpy as np
from glib import *
from simrun import *
print("(a) EasyStar: thrust line z above the cg; elevator to hold the speed in level flight, and the speed/climb with neutral elevator")
for z in (0.0, 0.03, 0.06, 0.09):
    v = Variant(1, knobs=dict(thrust_z=z))
    out = []
    for V in (8.4, 12.0):
        r = trim_speed(v, V, 0.0)
        out.append(f"level {V} m/s: elevator {math.degrees(r[1][0]):+.2f} deg, throttle {r[1][2]:.3f}")
    x0 = v.trim_straight(guess=[8.0, 0.3, -0.1])
    res = []
    for thr in (0.156, 0.5, 1.0):
        x = v.trim_straight(throttle=thr, guess=[x0[0], x0[2], x0[7]])
        if x is None: res.append(f"thr {thr}: none"); continue
        V = math.hypot(x[0], x[2]); gam = x[7] - math.atan2(x[2], x[0])
        res.append(f"throttle {thr}: V={V:.2f} m/s climb {V*math.sin(gam):+.2f} m/s")
    print(f"  z={z*100:.0f} cm: " + "; ".join(out) + " | neutral elevator: " + "; ".join(res))
print("(b) propeller torque: steady bank with neutral controls at full throttle is not defined (the climb is spirally unstable);")
print("    rudder or aileron needed to hold wings level at full throttle, from the roll-moment balance of the linear model")
for which, q_over_t in ((0, 0.0116), (1, 0.0163)):
    v = Variant(which, knobs=dict(torque=q_over_t))
    x0 = v.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    xc = v.trim_straight(throttle=1.0, guess=[x0[0], x0[2], 0.3])
    # steady straight climb with the torque: no rates; 50 cm: unknowns u, v, w, theta, phi, rudder (a steady sideslip);
    # EasyStar: zero sideslip, unknowns u, w, theta, phi, aileron, rudder
    def f(z):
        if which == 0:
            x = [z[0], z[1], z[2], 0, 0, 0, z[4], z[3]]; ctrl = (0, z[5], 1.0, 0)
        else:
            x = [z[0], 0, z[1], 0, 0, 0, z[3], z[2]]; ctrl = (0, z[5], 1.0, z[4])
        return v.rhs(x, ctrl)[:6]
    z = newton(f, [xc[0], 0, xc[2], xc[7], 0, 0] if which == 0 else [xc[0], xc[2], xc[7], 0, 0, 0])
    V = math.hypot(xc[0], xc[2]); T = v.cfg["static_thrust"] * max(0, 1 - V / v.cfg["zero_thrust_speed"])
    if which == 0:
        print(f"  {v.name}: Q/T = {q_over_t} m -> torque {q_over_t*T*1000:.2f} mN m at full throttle (T={T:.2f} N); straight climb needs rudder {math.degrees(z[5]):+.2f} deg, "
              f"sideslip {math.degrees(math.asin(z[1]/V)):+.2f} deg, bank {math.degrees(z[4]):+.2f} deg")
    else:
        print(f"  {v.name}: Q/T = {q_over_t} m -> torque {q_over_t*T*1000:.2f} mN m at full throttle (T={T:.2f} N); straight climb without sideslip needs aileron {math.degrees(z[4]):+.2f} deg, "
              f"rudder {math.degrees(z[5]):+.2f} deg, bank {math.degrees(z[3]):+.2f} deg")
    # time domain: hands-off full throttle from glide trim, exact symmetric start
    rows = fly(v, x0, lambda t: (0, 0, 1.0, 0), 20.0, height=100.0, log_every=20)
    t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
    at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
    print(f"     hands-off at full throttle: bank at 2 s {math.degrees(at(2)['roll']):+.1f}, at 5 s {math.degrees(at(5)['roll']):+.1f} deg; passes 30 deg at t={t30}; height after 20 s {rows[-1]['h']-100:+.1f} m")
