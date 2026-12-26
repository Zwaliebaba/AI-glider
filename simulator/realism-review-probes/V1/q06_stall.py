#!/usr/bin/env python3
"""Claim 2: sharpness of the stall and what follows from it. Own probe on the repository's model
(libv1.so with no switch) and on the softer curve (V_BLEND=12, V_FLOOR=0.9)."""
import math, sys
import numpy as np
from v1lib import *

def section_curve(name):
    a = make(name)
    sec = a.panels[0].section
    slope, a0, clmax = sec.lift_slope, sec.zero_lift_angle, sec.max_lift
    blend = float(os.environ.get('V_BLEND', 3)); floor = float(os.environ.get('V_FLOOR', 0))
    def cl(alpha):
        lin = slope * (alpha - a0)
        plate = max(-0.8, min(0.8, 1.1 * math.sin(2 * alpha)))
        if floor > 0 and abs(alpha) < math.radians(35):
            plate = max(plate, floor * clmax) if lin > 0 else min(plate, -floor * clmax)
        s = max(0.0, min(1.0, (abs(lin) - clmax) / (slope * math.radians(blend))))
        return (1 - s) * max(-clmax, min(clmax, lin)) + s * plate
    a_stall = clmax / slope + a0
    pts = [(math.degrees(a_stall) + d, cl(a_stall + math.radians(d))) for d in (0, 1, 2, 3, 3.5, 5, 8, 12)]
    steep = min((cl(a_stall + math.radians(d + 0.05)) - cl(a_stall + math.radians(d - 0.05))) / math.radians(0.1) for d in np.arange(0.1, 12, 0.1))
    return a_stall, pts, steep

def roll_root_past_stall(name):
    """Largest d(p_dot)/dp over symmetric states with the wing between the peak and the end of the blend."""
    a = make(name)
    cfg = a.config
    sec = a.panels[0].section
    a_stall = sec.max_lift / sec.lift_slope + sec.zero_lift_angle
    S = cfg.span * cfg.chord
    vs = math.sqrt(2 * cfg.mass * G0 / (RHO * S * sec.max_lift))
    best = (-1e9, 0)
    for d in np.arange(0.0, 13, 0.25):
        alpha_body = a_stall + math.radians(d) - cfg.wing_incidence
        x = np.array([vs * math.cos(alpha_body), 0, vs * math.sin(alpha_body), 0, 0, 0, 0, alpha_body - 0.15])
        c = ctl()
        dp = 0.02
        xp = x.copy(); xp[3] += dp; xm = x.copy(); xm[3] -= dp
        lp = (xdot(a, xp, c)[3] - xdot(a, xm, c)[3]) / (2 * dp)
        if lp > best[0]:
            best = (lp, d)
    return best, vs

def ramp(name, rate_deg_s=5.0, bank0=0.5):
    a = make(name, speed=6 if name == '50' else 8)
    fly(a, ctl(), 40)
    a.state.attitude = euler_quat(math.radians(bank0), pitch_of(a.state.attitude), 0)
    cfg = a.config
    sec = a.panels[0].section
    a_stall = sec.max_lift / sec.lift_slope + sec.zero_lift_angle
    dt = 0.001
    t = 0.0; t_stall = None; t_30 = None; e_stall = None; v_stall = None
    while t < 20:
        e = rate_deg_s * t
        c = ctl(elevator_deg=e)
        lib.aircraft_step(C.byref(a), C.byref(c), Vec3(0, 0, 0), dt)
        t += dt
        x = state_of(a)
        # root strip angle (inner panel, dihedral 4 deg): use body alpha + incidence
        alpha_w = math.atan2(x[2], x[0]) + cfg.wing_incidence
        if t_stall is None and alpha_w >= a_stall:
            t_stall, e_stall, v_stall = t, e, speed(a)
        if t_stall is not None and abs(math.degrees(x[6])) >= 30:
            t_30 = t
            break
    return t_stall, e_stall, v_stall, (t_30 - t_stall) if t_30 else None

def held(name, elev, seconds=60):
    a = make(name, speed=6 if name == '50' else 8)
    fly(a, ctl(), 30)
    c = ctl(elevator_deg=elev)
    vs, ps, sk, bk = [], [], [], []
    dt = 0.002
    for i in range(int(seconds / dt)):
        lib.aircraft_step(C.byref(a), C.byref(c), Vec3(0, 0, 0), dt)
        if i * dt > seconds / 2 and i % 10 == 0:
            s = summary(a)
            vs.append(s['V']); ps.append(s['pitch']); sk.append(s['sink']); bk.append(s['bank'])
    return min(vs), max(vs), min(ps), max(ps), max(sk), min(sk), max(abs(b) for b in bk), summary(a)

def stall_trim(name):
    """Steady-glide elevator at which the wing reaches C_Lmax, and the speed there."""
    a = make(name)
    cfg = a.config; sec = a.panels[0].section
    a_stall = sec.max_lift / sec.lift_slope + sec.zero_lift_angle
    lo, hi = 0.0, 6.0
    x = None
    for _ in range(40):
        mid = (lo + hi) / 2
        x = trim_straight(a, ctl(elevator_deg=mid), x0=[6 if name == '50' else 8, 0, 0.5, 0, 0, 0, 0, 0])
        alpha_w = math.atan2(x[2], x[0]) + cfg.wing_incidence
        if alpha_w < a_stall - 1e-9 and abs(xdot(a, x, ctl(elevator_deg=mid))[[0, 2, 4]]).max() < 1e-8:
            lo = mid
        else:
            hi = mid
    x = trim_straight(a, ctl(elevator_deg=lo), x0=[6 if name == '50' else 8, 0, 0.5, 0, 0, 0, 0, 0])
    return lo, flight_values(a, x)

for label, var in (('code', {}), ('soft: blend 12 deg, floor 0.9', dict(V_BLEND=12, V_FLOOR=0.9))):
    set_variant(**var)
    print(f"=== {label}")
    for name in ('50', 'es'):
        a_stall, pts, steep = section_curve(name)
        print(f"{name}: section peak at {math.degrees(a_stall):.2f} deg; CL at +0,1,2,3,3.5,5,8,12 deg: " + " ".join(f"{c:.3f}" for _, c in pts) + f"; steepest slope {steep:.1f}/rad")
        (lp, d), vs = roll_root_past_stall(name)
        print(f"{name}: largest roll acceleration per roll rate with the wing {d:.2f} deg past the peak at {vs:.2f} m/s: {lp:+.1f} 1/s")
        if not var:
            e, fv = stall_trim(name)
            print(f"{name}: steady glide with the wing at C_Lmax: elevator {e:+.2f} deg ({e/25*100:.1f}% of travel), speed {fv['V']:.2f} m/s, sink {fv['sink']:.2f}")
        ts, es, vs2, d30 = ramp(name)
        print(f"{name}: elevator ramp 5 deg/s from the glide with 0.5 deg of bank: wing at C_Lmax at t={ts:.2f} s (elevator {es:.1f} deg, {vs2:.2f} m/s); 30 deg of bank {d30 if d30 is None else round(d30, 2)} s later")
        for elev in ((3, 4, 5, 12) if name == '50' else (4, 5, 12)):
            r = held(name, elev)
            print(f"{name}: held {elev:+d} deg, last 30 s of 60: speed {r[0]:.1f}..{r[1]:.1f} m/s, pitch {r[2]:.0f}..{r[3]:.0f} deg, sink {r[5]:.1f}..{r[4]:.1f} m/s, |bank| max {r[6]:.0f}; end V {r[7]['V']:.1f} sink {r[7]['sink']:.1f} bank {r[7]['bank']:.0f}")
set_variant()
