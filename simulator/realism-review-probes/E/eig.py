# Reads the Jacobians printed by lin (probe E2) and prints the modes.
# Usage: ./lin | python3 eig.py
import sys
import numpy as np

lines = sys.stdin.read().splitlines()
i = 0
stall = {}
while i < len(lines):
    line = lines[i]
    if line.startswith("CASE"):
        J = np.array([[float(v) for v in lines[i + 1 + r].split()] for r in range(10)])
        ev = np.linalg.eigvals(J)
        ev = ev[np.argsort(-np.abs(ev))]
        name = line.split()[1]
        big = np.max(np.abs(ev))
        unstable = np.max(ev.real)
        if "_stall_t" in name:
            key = name.split("_stall_t")[0]
            stall.setdefault(key, []).append((float(name.split("_t")[1]), big, unstable, line))
        else:
            print(line)
            shown = []
            for e in ev:
                if abs(e) < 1e-6 or e.imag < 0:
                    continue
                if abs(e.imag) > 1e-9:
                    wn = abs(e)
                    shown.append(f"    oscillation {e.real:+.3f} +- {e.imag:.3f}j /s: period {2*np.pi/e.imag:.3f} s, damping ratio {-e.real/wn:.3f}")
                else:
                    kind = "time constant" if e.real < 0 else "time to double"
                    val = -1 / e.real if e.real < 0 else np.log(2) / e.real
                    shown.append(f"    real {e.real:+.4f} /s: {kind} {val:.4f} s")
            print("\n".join(shown))
            print(f"    fastest |lambda| = {big:.2f} /s -> RK4 stability limit dt < {2.785/big*1000:.1f} ms; margin of the 1 ms step: factor {2.785/big/0.001:.0f}; |lambda| dt = {big*0.001:.4f}")
        i += 11
    else:
        print(line)
        i += 1
for key, rows in stall.items():
    print(f"FROZEN POINTS THROUGH THE STALL, {key}: t_s, largest |lambda| /s, largest real part /s (time to double, ms)")
    for t, big, unstable, line in rows:
        parts = line.split()
        print(f"   t={t:4.2f} speed={parts[3]} bank={parts[7]:>8} |lambda|max={big:8.1f}  max Re={unstable:+8.2f}" + (f"  (doubles in {np.log(2)/unstable*1000:.0f} ms)" if unstable > 0.05 else ""))
    worst = max(rows, key=lambda r: r[1])
    print(f"   worst |lambda| = {worst[1]:.1f} /s at t={worst[0]} -> RK4 limit {2.785/worst[1]*1000:.1f} ms, margin of 1 ms: factor {2.785/worst[1]/0.001:.1f}")
    worst = max(rows, key=lambda r: r[2])
    print(f"   worst growth = {worst[2]:.1f} /s at t={worst[0]} -> doubling time {np.log(2)/worst[2]*1000:.1f} ms")
