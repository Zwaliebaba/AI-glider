# usage: python3 summarise_hands_off.py out/hands_off_wind.csv
import sys, csv, collections
rows = list(csv.DictReader(open(sys.argv[1])))
groups = collections.defaultdict(list)
for r in rows:
    groups[(r['airframe'], float(r['wind']))].append(r)
print("airframe  wind  throws  landed  crashed  share landed   sink at touch: median  max    distance: min  median  max")
for (airframe, wind), g in sorted(groups.items()):
    landed = sum(r['end'] == 'landed' for r in g)
    crashed = sum(r['end'] == 'crashed' for r in g)
    sink = sorted(float(r['sink']) for r in g)
    dist = sorted(float(r['distance']) for r in g)
    print(f"{airframe:8s}  {wind:3.0f}   {len(g):4d}    {landed:4d}    {crashed:4d}      {landed/len(g)*100:5.1f}%          {sink[len(sink)//2]:5.2f}  {sink[-1]:5.2f}          {dist[0]:5.1f}  {dist[len(dist)//2]:5.1f}  {dist[-1]:5.1f}")
