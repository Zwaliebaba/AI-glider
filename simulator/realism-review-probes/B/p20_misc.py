# Leftovers: (a) cg position against trim and longitudinal modes; (b) hands-off full-throttle climb with a small bank;
# (c) usable elevator range as a share of stick travel; (d) inertia estimate from the mass budget.
import math, numpy as np
from glib import *
from simrun import *

print("(a) cg position (model only: wing and tail moved together relative to the cg), glide, neutral elevator")
for which in (0, 1):
    for dx in (-0.05, -0.025, 0.0, 0.025, 0.05):
        m = Model(which)
        c0 = dict(m.cfg)
        m.cfg["wing_ahead_of_cg"] = c0["wing_ahead_of_cg"] + dx * c0["chord"]; m.cfg["tail_arm"] = c0["tail_arm"] - dx * c0["chord"]; m.apply()
        x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
        V = math.hypot(x0[0], x0[2]); A = m.jacobian(x0, (0, 0, 0, 0))
        S, c, mass, Iyy = c0["span"] * c0["chord"], c0["chord"], c0["mass"], c0["Iyy"]
        qb = 0.5 * RHO * V * V
        sm = -(A[4, 2] * Iyy * V / (qb * S * c)) / (-A[2, 2] * mass * V / (qb * S))
        cl = classify(m, x0, (0, 0, 0, 0)); sp, ph = describe(cl["short_period"][0]), describe(cl["phugoid"][0])
        a = 2 * math.pi / (1 + 2 / (c0["span"] / c0["chord"])); marg = math.degrees(c0["max_lift"] / a + math.radians(-4) - c0["wing_incidence"] - math.atan2(x0[2], x0[0]))
        sps = f"wn={sp['wn']:.1f} zeta={sp['zeta']:.2f}" if sp["kind"] == "osc" else f"real {cl['short_period'][0].real:.1f},{cl['short_period'][1].real:.1f}"
        print(f"  {m.name:9s} cg {dx*100:+5.1f}% chord ({dx*c0['chord']*1000:+5.1f} mm): trim V={V:.2f} m/s, static margin {sm*100:4.1f}%, alpha margin to CLmax {marg:.2f} deg, "
              f"short period {sps}, phugoid T={ph['period']:.2f} s zeta={ph['zeta']:.3f}")

print("\n(b) hands-off full-throttle climb from the glide speed with a 1 deg initial bank (aircraft_test climbs exactly symmetric)")
for which in (0, 1):
    m = Model(which)
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    x = x0.copy(); x[6] = math.radians(1.0)
    rows = fly(m, x, lambda t: (0, 0, 1.0, 0), 40.0, height=100.0, log_every=20)
    t30 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(30)); t60 = first_time(rows, lambda r: abs(r["roll"]) > math.radians(60))
    at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
    hmax = max(rows, key=lambda r: r["h"])
    print(f"  {m.name}: bank passes 30 deg at t={t30}, 60 deg at t={t60}; highest point {hmax['h']-100:.1f} m above the start at t={hmax['t']:.1f} s; "
          f"at 40 s: bank {math.degrees(rows[-1]['roll']):.0f} deg, V {rows[-1]['V']:.1f} m/s, climb {-rows[-1]['vel'][2]:+.2f} m/s, height {rows[-1]['h']-100:+.1f} m")

print("\n(c) elevator range between the dive and the stall as a share of the 25 deg travel (glide)")
for which in (0, 1):
    m = Model(which)
    x0 = m.trim_straight(guess=[6.0 if which == 0 else 8.0, 0.3, -0.1])
    cfg = m.cfg; a = 2 * math.pi / (1 + 2 / (cfg["span"] / cfg["chord"])); a_st = cfg["max_lift"] / a + math.radians(-4) - cfg["wing_incidence"]
    x = x0.copy(); up = None
    for de in np.arange(0, 6.001, 0.05):
        xn = m.trim_straight(elevator=math.radians(de), guess=[x[0], x[2], x[7]])
        x = xn
        if math.atan2(x[2], x[0]) >= a_st: up = de; break
    x = x0.copy(); down = None
    for de in np.arange(0, -8.001, -0.05):
        xn = m.trim_straight(elevator=math.radians(de), guess=[x[0], x[2], x[7]])
        if xn is None: break
        x = xn
        if math.hypot(x[0], x[2]) > 2 * math.hypot(x0[0], x0[2]): down = de; break
    print(f"  {m.name}: wing at CLmax in steady glide from elevator +{up:.2f} deg ({up/25*100:.0f}% of back stick; a keyboard key gives {0.35*25.6:.1f} deg); "
          f"trim speed doubles at {down:.2f} deg ({-down/25*100:.0f}% of forward stick)")

print("\n(d) inertia of the 50 cm glider from a mass build-up (assumed layout, kg and m; x forward of the cg, z down)")
parts = [  # name, mass, x, y-halfspan (uniform bar along y if >0), z, own length along x
    ("wing foam (span 0.5, uniform)", 0.014, -0.010, 0.25, -0.015, 0.11),
    ("fuselage pod and boom", 0.012, -0.050, 0.0, 0.0, 0.40),
    ("tail surfaces", 0.004, -0.265, 0.07, -0.02, 0.05),
    ("battery", 0.022, 0.035, 0.0, 0.010, 0.056),
    ("motor, propeller, controller (nose)", 0.008, 0.110, 0.0, 0.0, 0.02),
    ("board, camera, receiver, wiring", 0.0105, 0.060, 0.0, 0.0, 0.04),
    ("servos", 0.0046, -0.020, 0.0, 0.0, 0.02),
    ("reserve", 0.006, 0.0, 0.0, 0.0, 0.05),
]
M = sum(p[1] for p in parts); xcg = sum(p[1] * p[2] for p in parts) / M; zcg = sum(p[1] * p[4] for p in parts) / M
Ixx = Iyy = Izz = Ixz = 0
for name, mm, x, hy, z, lx in parts:
    dx, dz = x - xcg, z - zcg
    iy_own = mm * lx * lx / 12; ix_own = mm * (2 * hy) ** 2 / 12
    Ixx += ix_own + mm * dz * dz; Iyy += iy_own + mm * (dx * dx + dz * dz); Izz += ix_own + iy_own + mm * dx * dx; Ixz += mm * dx * dz
print(f"  total {M*1000:.1f} g, cg at x={xcg*1000:+.1f} mm of the assumed origin; Ixx={Ixx:.2e} Iyy={Iyy:.2e} Izz={Izz:.2e} Ixz={Ixz:+.1e} kg m2")
print(f"  model: Ixx=3.8e-04 Iyy=3.1e-04 Izz=6.7e-04; ratios model/build-up: {3.8e-4/Ixx:.2f}, {3.1e-4/Iyy:.2f}, {6.7e-4/Izz:.2f}; Ixz/Ixx(model) = {Ixz/3.8e-4:+.2f}")
for wing_mass in (0.010, 0.018):
    print(f"  wing foam of {wing_mass*1000:.0f} g instead of 14 g: Ixx = {wing_mass*0.25/12 + 0.004*0.14**2/12 + 2e-6:.2e}")
