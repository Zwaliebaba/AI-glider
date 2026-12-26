# Compares the outputs of repro built in several configurations with the first one (gcc_O3).
import math, os, sys
out = sys.argv[1]
names = ["gcc_O3", "gcc_O0", "gcc_O3_fma", "gcc_O3_ulp", "clang_O3", "clang_O3_fma", "clang_libcxx"]
def parse(name):
    rows = []
    for line in open(os.path.join(out, name, "out.txt")):
        p = line.split()
        if p[1].startswith("t="):
            t = float(p[1][2:]) if len(p[1]) > 2 else float(p[2]); k = p.index("pos")
            rows.append((p[0], t, [float(x) for x in p[k+1:k+4]], float(p[p.index("bank")+1]), float(p[p.index("speed")+1]),
                         [float(x) for x in p[p.index("wind")+1:p.index("wind")+4]]))
        else:
            rows.append((p[0], "touchdown", float(p[3]), float(p[5])))
    return rows
ref = parse(names[0])
print("reference", names[0])
for r in ref:
    print("  ", r)
for name in names[1:]:
    rows = parse(name)
    print(f"{name}: difference from {names[0]}")
    identical = open(os.path.join(out, name, "out.txt")).read() == open(os.path.join(out, names[0], "out.txt")).read()
    if identical:
        print("   output identical in every printed digit")
        continue
    for a, b in zip(ref, rows):
        if a[1] == "touchdown":
            print(f"   {a[0]} touchdown distance {a[2]:.6f} -> {b[2]:.6f} m, sink {a[3]:.6f} -> {b[3]:.6f} m/s")
        else:
            d = math.dist(a[2], b[2]); dw = math.dist(a[5], b[5])
            print(f"   {a[0]} t={a[1]:6.2f}  position differs {d:10.3e} m   bank {a[3]:+8.3f} -> {b[3]:+8.3f} deg   airspeed {a[4]:.3f} -> {b[4]:.3f}   wind differs {dw:.3e} m/s")
