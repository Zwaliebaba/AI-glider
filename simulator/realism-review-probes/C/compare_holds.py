# Probe C3 analysis: the "holds" scenario under several wind models, same seeds.
# usage: python3 compare_holds.py label=file.csv ...
import sys, csv, collections, statistics as st
models = [a.split('=') for a in sys.argv[1:]]
data = {}
for label, name in models:
    for r in csv.DictReader(open(name)):
        data.setdefault((r['airframe'], float(r['wind'])), {}).setdefault(label, []).append({k: (float(v) if k != 'airframe' else v) for k, v in r.items()})
def band(wind):
    return dict(h=(2.5 + 0.5 * wind), v_low=0.85 - 0.06 * wind, v_high=1.15 + 0.08 * wind, bank=5 + 2 * wind,
                att=4 + 0.5 * wind, verr=0.9 + 0.35 * wind, cbank=5 + 2.5 * wind, ch=3 + 0.5 * wind, catt=4 + 0.7 * wind)
for (airframe, wind), by in sorted(data.items()):
    b = band(wind)
    print(f"\n{airframe}, wind {wind:.0f} m/s, {len(next(iter(by.values())))} seeds   (test limits: height -{b['h']:.1f}/+{b['h']:.1f} m, speed {b['v_low']:.2f}..{b['v_high']:.2f} of cruise, "
          f"bank +-{b['bank']:.0f} deg, attitude error {b['att']:.1f} deg, speed error {b['verr']:.2f} m/s; circle: bank +-{b['cbank']:.0f}, height +-{b['ch']:.1f}, attitude {b['catt']:.1f})")
    print("  model      runs outside limits | LEVEL 60 s: height sd  lowest  highest | speed sd  lowest highest | bank sd  largest | att.err  spd.err  h.err  pos.err | sideslip rms | rudder sd  elev sd  thr sd | CIRCLE: bank dev low/high   height low/high  att.err")
    for label, _ in models:
        g = by.get(label)
        if not g: continue
        m = lambda k: st.mean(r[k] for r in g)
        lo = lambda k: min(r[k] for r in g)
        hi = lambda k: max(r[k] for r in g)
        bad_l = sum(r['level_bad'] > 0 for r in g); bad_c = sum(r['circle_bad'] > 0 for r in g)
        bank_big = max(max(-r['l_bank_low'], r['l_bank_high']) for r in g)
        print(f"  {label:10s} level {bad_l:2d}  circle {bad_c:2d}  |   {m('l_h_sd'):6.2f}      {lo('l_h_low'):6.2f}  {hi('l_h_high'):6.2f}  |  {m('l_v_sd'):5.2f}    {lo('l_v_low'):5.2f}  {hi('l_v_high'):5.2f}  | {m('l_bank_sd'):5.2f}    {bank_big:5.1f}   |"
              f"  {hi('l_att_err'):5.2f}    {hi('l_v_err'):5.2f}   {hi('l_h_err'):5.2f}  {hi('l_pos_err'):5.2f}   |    {m('l_beta_rms'):5.2f}     |   {m('l_rud_sd'):5.2f}     {m('l_elev_sd'):5.2f}   {m('l_thr_sd'):5.3f}  |"
              f"       {lo('c_bank_low'):6.1f}/{hi('c_bank_high'):5.1f}       {lo('c_h_low'):5.2f}/{hi('c_h_high'):5.2f}    {hi('c_att_err'):5.2f}")
