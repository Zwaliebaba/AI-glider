# Prints a CSV file as an aligned table. usage: python3 show.py file.csv [columns to drop,...]
import sys, csv
rows = list(csv.reader(open(sys.argv[1])))
drop = set(sys.argv[2].split(',')) if len(sys.argv) > 2 else set()
keep = [i for i, name in enumerate(rows[0]) if name not in drop]
rows = [[r[i] for i in keep] for r in rows]
width = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
for r in rows:
    print("  ".join(c.rjust(w) for c, w in zip(r, width)))
