# Control response from glide trim, servo lag 0.04 s as in flight.cpp, motor off, calm air.
import math, numpy as np
from glib import *
from simrun import *

def summarize(rows, T):
    t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30))
    t60 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(60))
    early = [r for r in rows if r["t"] <= 1.0]   # peaks within the first second only
    pmax = max(early, key=lambda r: abs(r["rates"][0]))
    bmax = max(early, key=lambda r: abs(r["beta"]))
    def at(t):
        return min(rows, key=lambda r: abs(r["t"] - t))
    tv10 = first_time(rows, lambda r: r["V"] > 10)
    ts2 = first_time(rows, lambda r: r["vel"][2] > 2.0)
    return t30, t60, pmax, bmax, at, tv10, ts2

m = Model(0)
x0 = m.trim_straight(guess=[6.0, 0.3, -0.1])
print("50cm: rudder step from glide trim (5.90 m/s)")
print("  rudder   t to 30deg  t to 60deg  peak p [deg/s] at t (first 1 s)  peak beta (first 1 s)   bank@1s  bank@2s  bank@5s  V@5s  h lost@5s  V@10s  h lost@10s  t(V>10)  t(sink>2)")
for dr in (1, 2, 5, 8.96, 12.5, 25):
    rows = fly(m, x0, lambda t: (0, math.radians(dr), 0, 0), 15.0, servo_lag=0.04, height=300)
    t30, t60, pmax, bmax, at, tv10, ts2 = summarize(rows, 15)
    f = lambda v: "   -  " if v is None else f"{v:6.2f}"
    print(f"  {dr:5.2f}    {f(t30)}      {f(t60)}     {math.degrees(pmax['rates'][0]):7.1f} @ {pmax['t']:.2f}     {math.degrees(bmax['beta']):6.2f}    "
          f"{math.degrees(at(1)['roll']):6.1f}   {math.degrees(at(2)['roll']):6.1f}   {math.degrees(at(5)['roll']):6.1f}  {at(5)['V']:5.2f}  {300-at(5)['h']:6.1f}    "
          f"{at(10)['V']:5.2f}   {300-at(10)['h']:6.1f}    {f(tv10)}   {f(ts2)}")
print("  full rudder, time history:")
rows = fly(m, x0, lambda t: (0, math.radians(25), 0, 0), 8.0, servo_lag=0.04, height=300)
show(rows, every=0.5)

# lateral control derivative of the rudder at trim
A = m.jacobian(x0, (0, 0, 0, 0)); B = m.control_matrix(x0, (0, 0, 0, 0))
print("  rudder derivatives at trim per rad: Y=%.3f m/s2, L=%.2f rad/s2, N=%.2f rad/s2" % (B[1, 1], B[3, 1], B[5, 1]))
print("  elevator derivatives at trim per rad: X=%.3f, Z=%.3f m/s2, M=%.2f rad/s2" % (B[0, 0], B[2, 0], B[4, 0]))

for which in (0, 1):
    m = Model(which)
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    A = m.jacobian(x0, (0, 0, 0, 0)); B = m.control_matrix(x0, (0, 0, 0, 0))
    V = math.hypot(x0[0], x0[2])
    print(f"\n{m.name}: elevator step from glide trim")
    print(f"  M_de = {B[4,0]:.1f} rad/s2 per rad = {B[4,0]*math.pi/180*180/math.pi*math.pi/180:.3f} rad/s2 per deg = {B[4,0]:.1f} deg/s2 per deg")
    # steady-state short-period response (phugoid frozen): solve 2x2 (w,q) with u, theta fixed
    Asp = A[np.ix_([2, 4], [2, 4])]; Bsp = B[np.ix_([2, 4], [0])]
    ss = -np.linalg.solve(Asp, Bsp).flatten()
    nz = V * ss[1] / G
    print(f"  short-period steady state per deg of elevator: q = {ss[1]:.2f} deg/s, delta-alpha = {math.degrees(ss[0]/V)*math.pi/180:.3f} deg, delta-n = {nz*math.pi/180:.3f} g  -> elevator per g = {1/(nz*math.pi/180):.2f} deg")
    print("  elev   peak q [deg/s] at t   q@0.1s  pitch change@0.5s  nz peak [g] at t   V min/max in 10 s   new trim V")
    for de in (-5, -2, -1, 1, 2, 5, 10):
        rows = fly(m, x0, lambda t: (math.radians(de), 0, 0, 0), 10.0, servo_lag=0.04, height=300, log_every=5)
        qmax = max(rows[:int(1.0/0.005)], key=lambda r: abs(r["rates"][1]))
        # load factor from flight path: n = (V*gamma_dot)/g + cos(gamma); estimate via finite differences on velocity
        nzmax = (1.0, 0)
        for i in range(1, min(len(rows) - 1, 400)):
            a = (rows[i + 1]["vel"] - rows[i - 1]["vel"]) / (rows[i + 1]["t"] - rows[i - 1]["t"])
            spec = a - np.array([0, 0, G])
            # body z specific force
            ph, th = rows[i]["roll"], rows[i]["pitch"]
            zb = np.array([math.sin(th) * -1 * 0 + 0, 0, 0])
            # body z axis in earth (psi~0 in symmetric flight): (-sin th * cos ph ... ) use full formula with yaw
            ps = rows[i]["yaw"]
            zb = np.array([math.cos(ph) * math.sin(th) * math.cos(ps) + math.sin(ph) * math.sin(ps),
                           math.cos(ph) * math.sin(th) * math.sin(ps) - math.sin(ph) * math.cos(ps),
                           math.cos(ph) * math.cos(th)])
            n = -float(spec @ zb) / G
            if abs(n - 1) > abs(nzmax[0] - 1): nzmax = (n, rows[i]["t"])
        at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
        tr = m.trim_straight(elevator=math.radians(de), guess=[x0[0], x0[2], x0[7]])
        vt = math.hypot(tr[0], tr[2]) if tr is not None else float("nan")
        print(f"  {de:4.0f}   {math.degrees(qmax['rates'][1]):7.1f} @ {qmax['t']:.3f}     {math.degrees(at(0.1)['rates'][1]):6.1f}    {math.degrees(at(0.5)['pitch'] - x0[7]):6.1f} deg        "
              f"{nzmax[0]:5.2f} @ {nzmax[1]:.2f}     {min(r['V'] for r in rows):5.2f} / {max(r['V'] for r in rows):5.2f}       {vt:6.2f}")

m = Model(1)
x0 = m.trim_straight(guess=[8.0, 0.3, -0.1])
A = m.jacobian(x0, (0, 0, 0, 0)); B = m.control_matrix(x0, (0, 0, 0, 0))
print("\nEasyStar: aileron step from glide trim (8.16 m/s)")
print("  aileron derivatives at trim per rad: L=%.2f rad/s2, N=%.3f rad/s2;  rudder: L=%.3f, N=%.3f; L_p=%.2f" % (B[3, 3], B[5, 3], B[3, 1], B[5, 1], A[3, 3]))
print("  linear steady roll rate per deg of aileron = %.2f deg/s (helix angle pb/2V = %.4f rad per deg)" % (-B[3, 3] / A[3, 3], -B[3, 3] / A[3, 3] * math.pi / 180 * m.cfg["span"] / (2 * 8.16)))
print("  aileron  t to 30deg  t to 60deg  peak p [deg/s] at t   p@0.3s   peak beta   bank@1s  bank@2s   V@5s  h lost@5s")
for da in (1, 2.5, 5, 8.96, 10, 12.5, 15, 20, 25):
    rows = fly(m, x0, lambda t: (0, 0, 0, math.radians(da)), 10.0, servo_lag=0.04, height=300, log_every=10)
    t30, t60, pmax, bmax, at, tv10, ts2 = summarize(rows, 10)
    f = lambda v: "   -  " if v is None else f"{v:6.2f}"
    print(f"  {da:5.2f}    {f(t30)}      {f(t60)}     {math.degrees(pmax['rates'][0]):7.1f} @ {pmax['t']:.2f}   {math.degrees(at(0.3)['rates'][0]):6.1f}    {math.degrees(bmax['beta']):6.2f}    "
          f"{math.degrees(at(1)['roll']):6.1f}   {math.degrees(at(2)['roll']):6.1f}   {at(5)['V']:5.2f}  {300-at(5)['h']:6.1f}")
print("EasyStar: rudder step, and roll stick moving aileron and rudder together (as the cockpit does)")
for label, sched in (("rudder 5", lambda t: (0, math.radians(5), 0, 0)), ("rudder 25", lambda t: (0, math.radians(25), 0, 0)),
                     ("ail+rud 5", lambda t: (0, math.radians(5), 0, math.radians(5))), ("ail+rud 25", lambda t: (0, math.radians(25), 0, math.radians(25)))):
    rows = fly(m, x0, sched, 10.0, servo_lag=0.04, height=300, log_every=10)
    t30, t60, pmax, bmax, at, tv10, ts2 = summarize(rows, 10)
    f = lambda v: "   -  " if v is None else f"{v:6.2f}"
    print(f"  {label:11s}  t30={f(t30)}  t60={f(t60)}  peak p={math.degrees(pmax['rates'][0]):7.1f} @ {pmax['t']:.2f}  peak beta={math.degrees(bmax['beta']):6.2f}  "
          f"bank@1s={math.degrees(at(1)['roll']):6.1f}  bank@2s={math.degrees(at(2)['roll']):6.1f}  V@5s={at(5)['V']:5.2f}  h lost@5s={300-at(5)['h']:6.1f}")
