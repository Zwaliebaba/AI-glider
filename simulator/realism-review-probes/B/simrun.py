"""Time-simulation helper: flies the model with a control schedule, optional first-order servo lag (as flight.cpp, 0.04 s)."""
import math, numpy as np
from glib import *

def fly(m, x0, schedule, T, dt=0.001, servo_lag=0.0, height=100.0, log_every=20, wind=(0, 0, 0), perturb=None):
    """schedule(t) -> (elevator, rudder, throttle, aileron) commanded [rad]. Returns list of dict rows."""
    m.set_state(x0, height=height)
    if perturb is not None:
        m.lib.b_set_state_euler(*perturb)
    act = list(schedule(0.0))
    rows = []
    n = int(round(T / dt))
    for i in range(n + 1):
        t = i * dt
        cmd = schedule(t)
        if servo_lag > 0:
            for k in (0, 1, 3):
                act[k] += (cmd[k] - act[k]) * dt / servo_lag
            act[2] = cmd[2]
        else:
            act = list(cmd)
        if i % log_every == 0:
            s = m.state()
            vb = s["vb"]
            s["t"] = t
            s["alpha"] = math.atan2(vb[2], vb[0])
            s["beta"] = math.asin(max(-1, min(1, vb[1] / max(s["V"], 1e-9))))
            s["ctrl"] = tuple(act)
            rows.append(s)
        m.step(act, n=1, dt=dt, wind=wind)
    return rows

def first_time(rows, cond):
    for r in rows:
        if cond(r):
            return r["t"]
    return None

def show(rows, every=1.0, extra=""):
    print("    t[s]  bank[deg] pitch[deg]  V[m/s]  alpha_body[deg] beta[deg]  p,q,r[deg/s]            h[m]   sink[m/s]" + extra)
    nxt = 0.0
    for r in rows:
        if r["t"] + 1e-9 >= nxt:
            print(f"   {r['t']:5.2f}  {math.degrees(r['roll']):8.2f}  {math.degrees(r['pitch']):8.2f}  {r['V']:7.3f}  "
                  f"{math.degrees(r['alpha']):8.2f}   {math.degrees(r['beta']):7.2f}   "
                  f"{math.degrees(r['rates'][0]):8.1f} {math.degrees(r['rates'][1]):8.1f} {math.degrees(r['rates'][2]):8.1f}  "
                  f"{r['h']:7.2f}  {r['vel'][2]:7.3f}")
            nxt += every
