# Trim tables: steady straight flight against elevator and throttle; stall, best glide, minimum sink.
import math, numpy as np
from glib import *

def info(m, x):
    u, w, th = x[0], x[2], x[7]
    V = math.hypot(u, w); a = math.atan2(w, u); gam = th - a
    S = m.cfg["span"] * m.cfg["chord"]
    CLtot = m.cfg["mass"] * G * math.cos(gam) / (0.5 * RHO * V * V * S)
    return V, a, gam, CLtot

for which in (0, 1):
    m = Model(which)
    S = m.cfg["span"] * m.cfg["chord"]
    print(f"\n##### {m.name}: glide (throttle 0) against elevator; continuation from neutral in both directions")
    print("  elev[deg]   V[m/s]  alpha_wing[deg]  gamma[deg]  sink[m/s]   L/D    CL    max Re(eig)  lateral max Re")
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    rows = []
    for direction in (+1, -1):
        x = x0.copy()
        de = 0.0
        while abs(de) <= 25.0001:
            xn = m.trim_straight(elevator=math.radians(de), guess=[x[0], x[2], x[7]])
            if xn is None:
                rows.append((de, None)); de += direction * 0.25; continue
            x = xn
            A = m.jacobian(x, (math.radians(de), 0, 0, 0))
            lon = np.linalg.eigvals(A[np.ix_(LON, LON)]); lat = np.linalg.eigvals(A[np.ix_(LAT, LAT)])
            rows.append((de, x.copy(), max(lon.real), max(lat.real)))
            de += direction * 0.25
    rows = sorted({r[0]: r for r in rows}.values(), key=lambda r: r[0])
    best_ld = None; min_sink = None; vmin = None
    for r in rows:
        if r[1] is None:
            if abs(r[0] * 2 - round(r[0] * 2)) < 1e-9: print(f"  {r[0]:7.2f}   no steady state found by continuation")
            continue
        V, a, gam, CL = info(m, r[1])
        sink = -V * math.sin(gam); ld = -1 / math.tan(gam)
        upright = CL > 0 and abs(gam) < math.pi / 2 and r[3] < 1.0   # leave out the inverted and the stalled branch
        if upright and (best_ld is None or ld > best_ld[0]): best_ld = (ld, V, r[0], sink)
        if upright and (min_sink is None or sink < min_sink[0]): min_sink = (sink, V, r[0], ld)
        if upright and (vmin is None or V < vmin[0]): vmin = (V, r[0], sink, CL, math.degrees(a + m.cfg["wing_incidence"]))
        if abs(r[0] - round(r[0])) < 1e-9 or (abs(r[0]) < 8 and abs(r[0] * 2 - round(r[0] * 2)) < 1e-9):
            print(f"  {r[0]:7.2f}   {V:7.3f}   {math.degrees(a + m.cfg['wing_incidence']):8.2f}      {math.degrees(gam):8.2f}   {sink:7.3f}  {ld:6.2f}  {CL:5.3f}   {r[2]:+8.3f}     {r[3]:+8.3f}")
    print(f"  upright, unstalled branch only. best glide: L/D={best_ld[0]:.2f} at V={best_ld[1]:.2f} m/s (elevator {best_ld[2]:+.2f} deg, sink {best_ld[3]:.3f})")
    print(f"  minimum sink: {min_sink[0]:.3f} m/s at V={min_sink[1]:.2f} m/s (elevator {min_sink[2]:+.2f} deg, L/D {min_sink[3]:.2f})")
    print(f"  lowest steady glide speed on the upright, unstalled branch (stall speed): V={vmin[0]:.3f} m/s at elevator {vmin[1]:+.2f} deg, sink {vmin[2]:.3f}, CL_total {vmin[3]:.3f}, wing alpha {vmin[4]:.2f} deg")
    print(f"  1 g stall speed from wing CLmax alone, sqrt(2W/(rho S CLmax)) = {math.sqrt(2*m.cfg['mass']*G/(RHO*S*m.cfg['max_lift'])):.3f} m/s")

    print(f"\n##### {m.name}: neutral elevator against throttle")
    print("  throttle   V[m/s]  gamma[deg]  climb[m/s]  power[W]  thrust[N]  max Re(eig) lon / lat")
    x = x0.copy()
    for thr in [0, 0.1, 0.15, 0.2, 0.3, 0.33, 0.4, 0.5, 0.6, 0.8, 1.0]:
        xn = m.trim_straight(throttle=thr, guess=[x[0], x[2], x[7]])
        if xn is None: print(f"  {thr:5.2f}  none"); continue
        x = xn
        V, a, gam, CL = info(m, x)
        A = m.jacobian(x, (0, 0, thr, 0))
        lon = np.linalg.eigvals(A[np.ix_(LON, LON)]); lat = np.linalg.eigvals(A[np.ix_(LAT, LAT)])
        T = m.cfg["static_thrust"] * thr * max(0, 1 - V / m.cfg["zero_thrust_speed"])
        print(f"  {thr:5.2f}     {V:7.3f}  {math.degrees(gam):8.2f}   {V*math.sin(gam):8.3f}   {m.power(thr, V):7.2f}   {T:7.3f}    {max(lon.real):+.3f} / {max(lat.real):+.3f}")

    print(f"\n##### {m.name}: level flight (gamma=0): elevator and throttle needed against speed")
    print("   V[m/s]  elevator[deg]  throttle  power[W]  alpha_wing[deg]")
    g = (0.05, 0.0, 0.2)
    for V in ([4.9, 5.0, 5.2, 5.5, 5.9, 6.4, 7, 8, 9, 10, 12] if which == 0 else [6.6, 6.8, 7, 7.5, 8.16, 8.4, 9, 10, 11, 12, 13, 14, 16, 18, 20]):
        r = trim_speed(m, V, 0.0, guess=g)
        if r is None: print(f"   {V:5.2f}   none"); continue
        x, c = r
        g = (math.atan2(x[2], x[0]), c[0], c[2])
        print(f"   {V:5.2f}    {math.degrees(c[0]):8.3f}     {c[2]:6.3f}   {m.power(c[2], V):7.2f}   {math.degrees(math.atan2(x[2], x[0]) + m.cfg['wing_incidence']):7.2f}")
