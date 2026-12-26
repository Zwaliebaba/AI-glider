# Probe C7 analysis. usage: python3 summarise_descent.py file.csv ...
import sys, csv, collections, statistics as st
for name in sys.argv[1:]:
    rows = list(csv.DictReader(open(name)))
    print(f"\n{name}")
    print("airframe  wind  runs | landed crashed still up | mean sink | worst bank: median max | fastest airspeed max | first touch: nose belly tail tip | "
          "at touch: |bank| median max | ground speed median max | sink median max | tailwind>0 | touch with |bank|>15 or tip first, counted as landed | distance median max")
    g = collections.defaultdict(list)
    for r in rows: g[(r['airframe'], float(r['wind']))].append(r)
    for (airframe, wind), v in sorted(g.items()):
        f = lambda k, rr=None: sorted(float(r[k]) for r in (rr if rr is not None else v))
        down = [r for r in v if r['end'] != 'flying']
        n = len(v)
        landed = [r for r in v if r['end'] == 'landed']
        touch = collections.Counter(r['first_touch'] for r in down)
        tips = touch['left tip'] + touch['right tip']
        roll = sorted(abs(float(r['touch_roll'])) for r in down) or [0]
        gs = f('touch_ground_speed', down) or [0]; sk = f('touch_sink', down) or [0]
        tail = sum(float(r['touch_tailwind']) > 0 for r in down)
        rough = sum((abs(float(r['touch_roll'])) > 15 or 'tip' in r['first_touch']) for r in landed)
        wb = f('worst_bank'); fa = f('fastest'); ms = f('mean_sink'); dist = f('distance', down) or [0]
        okmode = sum(int(r['mode_ok']) for r in v)
        print(f"{airframe:8s}  {wind:3.0f}   {n:3d} |  {len(landed):3d}    {sum(r['end']=='crashed' for r in v):3d}     {sum(r['end']=='flying' for r in v):3d}   |  {st.mean(ms):5.2f}   |    {wb[n//2]:5.1f} {wb[-1]:5.1f}    |      {fa[-1]:5.1f}       |    {touch['nose']:3d} {touch['belly']:3d} {touch['tail']:3d} {tips:3d}      |"
              f"     {roll[len(roll)//2]:5.1f} {roll[-1]:5.1f}   |   {gs[len(gs)//2]:5.1f} {gs[-1]:5.1f}   |  {sk[len(sk)//2]:4.2f} {sk[-1]:4.2f} |  {tail:3d}   |   {rough:3d} of {len(landed):3d}   |  {dist[len(dist)//2]:6.1f} {dist[-1]:6.1f}  (mode ok {okmode})")
