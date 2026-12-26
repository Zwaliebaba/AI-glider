#!/usr/bin/env python3
"""Verifier 3: percentiles of my own open-loop draws.  an_ol.py <out.csv> <a50|es>"""
import csv, sys
import numpy as np
rows = list(csv.DictReader(open(sys.argv[1]))); a = sys.argv[2]
nom, mc = rows[0], [r for r in rows[1:] if r['trim_ok'] == '1']
print(f"{sys.argv[1].split('/')[-1]}: {len(rows)-1} draws, trim solved for {len(mc)}")
def col(k): return np.array([float(r[k]) for r in mc])
def line(k, name):
    v = col(k); p = np.percentile(v, [5, 50, 95])
    print(f"  {name:44s} nominal {float(nom[k]):8.3f} | p5 {p[0]:8.3f}  p50 {p[1]:8.3f}  p95 {p[2]:8.3f}")
line('stall_speed', 'stall speed, m/s'); line('cruise_over_stall', 'cruise / stall'); line('bank1', 'bank after 60 s of 1 deg rudder, deg'); line('v1', 'airspeed after 60 s of 1 deg rudder, m/s')
line('t_glide_ratio', 'glide ratio (aircraft_test start)')
x = col('cruise_over_stall'); n = len(mc)
se = lambda p: 100 * (p * (1 - p) / n) ** 0.5
for lim in (1.2, 1.15, 1.1):
    p = (x < lim).mean(); print(f"  cruise below {lim} x stall: {100*p:.1f}% (+-{se(p):.1f})")
c = col('critical_rudder'); hist = {int(k): int((c == k).sum()) for k in sorted(set(c))}
p = (c <= 3).mean(); print(f"  smallest whole rudder angle that ends in a spiral dive: histogram {hist}; <= 3 deg in {100*p:.1f}% (+-{se(p):.1f})")
p = np.mean([r['test_all'] == '1' for r in mc]); print(f"  every aircraft_test band passes: {100*p:.1f}% (+-{se(p):.1f})")
bands = {'a50': [('t_trim_airspeed', 5.8, 6.5), ('t_glide_ratio', 6.5, 9.3), ('t_bank_after_upset', 0, 1), ('t_rudder2_bank5s', 5, 60), ('t_rudder1_bank', 3, 15), ('t_rudder1_airspeed', 5.5, 8), ('t_rudder5_airspeed', 12, 30), ('t_elevator2_airspeed', 6.5, 9), ('t_climb_rate', 2, 4), ('t_climb_power', 6.8, 10.2)],
         'es': [('t_trim_airspeed', 7.5, 9), ('t_glide_ratio', 8, 12), ('t_bank_after_upset', 0, 3), ('t_rudder1_bank', 3, 20), ('t_aileron5_bank1s', 5, 30), ('t_climb_rate', 2.5, 6), ('t_static_power', 130, 175)]}[a]
for k, lo, hi in bands:
    v = col(k); print(f"      {k:22s} [{lo:g}, {hi:g}] nominal {float(nom[k]):8.3f} pass {100*((v>=lo)&(v<=hi)).mean():5.1f}%")
