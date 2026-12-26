# Sensitivity of the modes and of the fixed-rudder fallback (D1) to parameters and to missing terms.
# Each line: one change against the baseline. Glide, motor off, neutral elevator.
import math, sys, numpy as np
from glib import *
from p03_rudder_turns import branch

def analyse(m, label, rud_deg=1.0):
    g = [6.0 if m.which == 0 else 8.0, 0.3, -0.1]
    x0 = m.trim_straight(guess=g)
    if x0 is None:
        print(f"  {label:44s} no straight trim"); return
    V = math.hypot(x0[0], x0[2])
    c = classify(m, x0, (0, 0, 0, 0))
    sp, ph = c["short_period"][0], c["phugoid"][0]
    dsp, dph = describe(sp), describe(ph)
    if "roll" in c:
        dr = describe(c["dutch_roll"][0]); tr = -1 / c["roll"].real; sroot = c["spiral"].real
        lat = f"roll tau={tr*1000:5.1f} ms  DR T={dr['period']:.3f} s z={dr['zeta']:.3f}  spiral root={sroot:+.4f}/s"
    else:
        lat = "lateral roots: " + " ".join(f"{z.real:+.3f}{z.imag:+.3f}j" for z in c["lat_raw"])
    lon = (f"SP wn={dsp['wn']:5.2f} z={dsp['zeta']:.3f}" if dsp["kind"] == "osc" else f"SP real {c['short_period'][0].real:+.1f},{c['short_period'][1].real:+.1f}")
    lon += (f"  PH T={dph['period']:.3f} s z={dph['zeta']:.3f}" if dph["kind"] == "osc" else f"  PH real {c['phugoid'][0].real:+.3f},{c['phugoid'][1].real:+.3f}")
    # fixed rudder steady state by continuation to rud_deg, then on to the angle where sink passes 2 m/s
    vals = list(np.arange(0.0, 12.01, 0.1))
    rows = branch(m, lambda d: (0, math.radians(d), 0, 0), vals, x0, quiet=True)
    b1 = next((r for r in rows if abs(r[0] - rud_deg) < 1e-9), None)
    b0 = rows[0]
    crit = next((r[0] for r in rows if r[3] > 2.0), None)
    unstable = next((r[0] for r in rows if r[6].real > 1e-6), None)
    if b1:
        d1 = f"0 deg: bank {math.degrees(b0[1][6]):+6.2f}  | {rud_deg:.0f} deg: bank {math.degrees(b1[1][6]):+6.2f} V {b1[2]:.2f} sink {b1[3]:.3f} R {b1[5]:5.1f} m"
    else:
        # the continuation fails where the straight glide is spirally neutral or unstable: fly it instead (180 s)
        from simrun import fly
        rows_t = fly(m, x0, lambda t: (0, math.radians(rud_deg), 0, 0), 180.0, height=3000, log_every=500)
        e = rows_t[-1]
        d1 = f"{rud_deg:.0f} deg, flown for 180 s (continuation failed): bank {math.degrees(e['roll']):+6.2f} V {e['V']:.2f} sink {e['vel'][2]:.3f}"
        crit = None
        for d in np.arange(0.5, 12.01, 0.5):
            rows_t = fly(m, x0, lambda t: (0, math.radians(d), 0, 0), 120.0, height=3000, log_every=500)
            if rows_t[-1]['vel'][2] > 2.0:
                crit = d; break
    d1 += f" | sink>2 m/s from rudder {('%.1f' % crit) if crit is not None else '>12'} deg" + (f" | unstable from {unstable:.1f}" if unstable is not None else "")
    print(f"  {label:44s} V={V:.3f}  {lon}  {lat}\n  {'':44s} {d1}")

def run(which):
    base = Variant(which)
    cfg0 = dict(base.cfg)
    print(f"\n===== {base.name} (glide)")
    analyse(Variant(which), "baseline")
    AR = cfg0["span"] / cfg0["chord"]
    kappa = 0.63 if which == 0 else 0.69
    analyse(Variant(which, knobs=dict(anti=kappa)), f"antisymmetric wing loading x{kappa} (lifting line)")
    for f in (0.75, 1.25):
        analyse(Variant(which, outer_dihedral=cfg0["outer_dihedral"] * f, inner_dihedral=cfg0["inner_dihedral"] * f), f"dihedral x{f}")
    for f in (0.75, 1.25):
        analyse(Variant(which, vertical_tail_area=cfg0["vertical_tail_area"] * f), f"fin area x{f}")
    for f in (0.75, 1.25):
        analyse(Variant(which, horizontal_tail_area=cfg0["horizontal_tail_area"] * f), f"horizontal tail area x{f}")
    for dx in (-0.1, +0.1):
        # cg moved by dx chords aft (+): wing and tail both move forward relative to the cg
        analyse(Variant(which, wing_ahead_of_cg=cfg0["wing_ahead_of_cg"] + dx * cfg0["chord"], tail_arm=cfg0["tail_arm"] - dx * cfg0["chord"]),
                f"cg {dx:+.2f} chord ({'aft' if dx > 0 else 'forward'})")
    for k in ("Ixx", "Iyy", "Izz"):
        for f in (0.7, 1.3):
            analyse(Variant(which, **{k: cfg0[k] * f}), f"{k} x{f}")
    for f in (-0.15, 0.15):
        analyse(Variant(which, knobs=dict(ixz=f * cfg0["Ixx"])), f"Ixz = {f:+.2f} Ixx")
    # body side force: area as a share of the fin's a*S, applied ahead of the cg
    fin_as = 2 * math.pi / (1 + 2 / 1.8) * cfg0["vertical_tail_area"]
    analyse(Variant(which, knobs=dict(side_area=0.5 * fin_as, side_x=0.3 * cfg0["tail_arm"])), "body side force = 0.5 fin, 0.3 tail arm ahead")
    analyse(Variant(which, knobs=dict(warp_deg=0.5)), "wing warp: 0.5 deg differential incidence")
    analyse(Variant(which, knobs=dict(fin_deg=1.0)), "fin set 1 deg off the centreline")
    analyse(Variant(which, knobs=dict(fin_deg=-1.0)), "fin set 1 deg off, other way")
    analyse(Variant(which, knobs=dict(warp_deg=-0.5)), "wing warp: -0.5 deg")
    analyse(Variant(which, wing_profile_drag=cfg0["wing_profile_drag"] * 1.25), "wing profile drag x1.25")
    analyse(Variant(which, mass=cfg0["mass"] * 1.1), "mass x1.1")

if __name__ == "__main__":
    for which in ((0, 1) if len(sys.argv) < 2 else (int(sys.argv[1]),)):
        run(which)
