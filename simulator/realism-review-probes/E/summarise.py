# Summarises the TSV lines of seeds / seeds_x: per scenario and check, the spread of the value over the
# seeds, the band, the number of failures, and how close the worst seed comes to the band.
# Usage: python3 summarise.py file.tsv [file.tsv ...] [--brief]
import sys, collections
brief = "--brief" in sys.argv
files = [a for a in sys.argv[1:] if not a.startswith("--")]
rows = collections.OrderedDict()
flights = set()
for name in files:
    for line in open(name):
        p = line.rstrip("\n").split("\t")
        if len(p) != 8 or p[0] != "R":
            continue
        _, tag, seed, what, value, low, high, ok = p
        rows.setdefault((tag, what.strip()), []).append((int(seed), float(value), float(low), float(high), int(ok)))
        flights.add((tag, seed))
total = sum(len(v) for v in rows.values())
failed = sum(1 for v in rows.values() for r in v if not r[4])
bad_flights = set()
for (tag, what), v in rows.items():
    for r in v:
        if not r[4]:
            bad_flights.add((tag, r[0]))
print(f"{len(flights)} flights, {total} checks, {failed} failed checks in {len(bad_flights)} flights")
if brief:
    by_tag = collections.OrderedDict()
    for (tag, what), v in rows.items():
        n = sum(1 for r in v if not r[4])
        by_tag.setdefault(tag, [0, 0, set()])
        by_tag[tag][0] += len(v); by_tag[tag][1] += n
        for r in v:
            if not r[4]: by_tag[tag][2].add(r[0])
    for tag, (n, f, s) in by_tag.items():
        seeds = len({r[0] for (t, w), v in rows.items() if t == tag for r in v})
        print(f"   {tag:28s} {f:4d} of {n:5d} checks failed, in {len(s):3d} of {seeds} flights")
    sys.exit()
for (tag, what), v in rows.items():
    vals = sorted(r[1] for r in v)
    low, high = v[0][2], v[0][3]
    n = len(vals)
    fails = sum(1 for r in v if not r[4])
    med = vals[n // 2]
    if low == high:  # yes/no check
        print(f"{tag:28s} {what:42s} n={n:3d}  yes {sum(1 for x in vals if x == 1):3d}  no {fails:3d}")
        continue
    span = high - low
    margin = min(vals[0] - low, high - vals[-1]) / span
    print(f"{tag:28s} {what:42s} n={n:3d}  min {vals[0]:8.3f}  median {med:8.3f}  max {vals[-1]:8.3f}  band [{low:g}, {high:g}]  fails {fails:3d}  smallest margin {100*margin:5.1f}% of band")
