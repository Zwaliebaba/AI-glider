# D8: the hands-off throw, flown with the flight model alone as flight.cpp does it (calm air):
# after the 0.3 s throw the glider is at 7.5 m/s along its nose, pitch 3 deg, height 1.8 m + 0.3 s * mean climb.
# Reports the margin to the stall during the first phugoid swing and the touchdown, against launch speed and pitch.
import math, numpy as np
from glib import *
from simrun import *

def throw(m, speed=7.5, pitch_deg=3.0, bank_deg=0.0, T=20.0):
    th = math.radians(pitch_deg)
    # position after the throw: velocity rises linearly to (speed) along the nose over 0.3 s -> 0.15 s * speed
    h0 = 1.8 + 0.15 * speed * math.sin(th)
    x0 = [speed, 0, 0, 0, 0, 0, math.radians(bank_deg), th]
    m.set_state(x0, height=h0)
    cfg = m.cfg; a = 2 * math.pi / (1 + 2 / (cfg["span"] / cfg["chord"]))
    a_stall = cfg["max_lift"] / a + math.radians(-4) - cfg["wing_incidence"]
    amax, vmin, hmax = -9, 99, h0
    t = 0.0
    scale = cfg["span"] / 0.8
    tip = m.panel(5)
    pts = [(0.13 * scale, 0, 0.02), (0, 0, 0.04), (-cfg["tail_arm"] - 0.05, 0, 0.01), (0, tip[1], tip[2]), (0, -tip[1], tip[2])]
    while t < T:
        m.step((0, 0, 0, 0), n=1, dt=0.001); t += 0.001
        s = m.state()
        al = math.atan2(s["vb"][2], s["vb"][0])
        amax = max(amax, al); vmin = min(vmin, s["V"]); hmax = max(hmax, s["h"])
        # ground contact as flight.cpp: lowest of five points
        ph, thh, ps = s["roll"], s["pitch"], s["yaw"]
        cph, sph, cth, sth = math.cos(ph), math.sin(ph), math.cos(thh), math.sin(thh)
        low = max(-s["h"] + (-sth * p[0] + sph * cth * p[1] + cph * cth * p[2]) for p in pts)
        if low >= 0:
            ok = s["vel"][2] < 2.0 and s["V"] < 10 and abs(math.degrees(ph)) < 35 and math.degrees(thh) > -25
            return dict(t=t + 0.3, dist=math.hypot(s["pos"][0] + 0.15 * speed * math.cos(th), s["pos"][1]), sink=s["vel"][2], V=s["V"], bank=math.degrees(ph), pitch=math.degrees(thh),
                        landed=ok, margin=math.degrees(a_stall - amax), vmin=vmin, hmax=hmax)
    return dict(t=None, margin=math.degrees(a_stall - amax), vmin=vmin, hmax=hmax, landed=None)

for which in (0, 1):
    m = Model(which)
    print(f"\n===== {m.name}: hands-off throw, calm (model only; flight_test gives {'18.148' if which == 0 else '17.798'} m)")
    print("  speed  pitch  bank0 | touchdown t   dist    sink    V     bank   pitch  verdict | least margin to CLmax [deg alpha]  min V  max height")
    for speed, pitch, bank in ((7.5, 3, 0), (6.5, 3, 0), (8.5, 3, 0), (9.5, 3, 0), (7.5, 10, 0), (7.5, 20, 0), (7.5, -5, 0), (8.5, 10, 0), (7.5, 3, 5), (7.5, 3, 10), (7.5, 10, 5), (8.5, 10, 5), (6.0, 3, 0), (5.5, 3, 0)):
        r = throw(m, speed, pitch, bank)
        if r["t"] is None:
            print(f"  {speed:4.1f}   {pitch:4.0f}   {bank:3.0f}  | no touchdown in 20 s; margin {r['margin']:.2f}"); continue
        print(f"  {speed:4.1f}   {pitch:4.0f}   {bank:3.0f}  |   {r['t']:5.2f}     {r['dist']:6.2f}  {r['sink']:5.2f}  {r['V']:5.2f}  {r['bank']:6.1f}  {r['pitch']:6.1f}  {'landed ' if r['landed'] else 'CRASHED'} |"
              f"   {r['margin']:6.2f}                         {r['vmin']:5.2f}   {r['hmax']:5.2f}")
