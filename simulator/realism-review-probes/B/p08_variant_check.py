# With all knobs at their defaults the patched copy must reproduce the repository's model exactly.
import numpy as np
from glib import *
rng = np.random.default_rng(1)
worst = 0.0
for which in (0, 1):
    a, b = Model(which), Variant(which)
    for _ in range(2000):
        x = [rng.uniform(3, 20), rng.uniform(-3, 3), rng.uniform(-3, 5), rng.uniform(-3, 3), rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-1.5, 1.5), rng.uniform(-1.2, 1.2)]
        c = [rng.uniform(-0.45, 0.45), rng.uniform(-0.45, 0.45), rng.uniform(0, 1), rng.uniform(-0.45, 0.45)]
        worst = max(worst, float(np.max(np.abs(a.rhs(x, c) - b.rhs(x, c)))))
print("largest difference between aircraft.c and aircraft_var.c (defaults) over 4000 random states:", worst)
