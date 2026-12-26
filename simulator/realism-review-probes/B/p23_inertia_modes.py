# modes of the 50 cm glider with the inertia of the mass build-up (p20 d) instead of the model's
import math, numpy as np
from glib import *
for label, kw in (("model inertia (3.8, 3.1, 6.7)e-4", {}), ("build-up, upper (3.05, 6.64, 9.56)e-4", dict(Ixx=3.05e-4, Iyy=6.64e-4, Izz=9.56e-4)),
                  ("build-up, lower (2.2, 4.5, 6.6)e-4", dict(Ixx=2.2e-4, Iyy=4.5e-4, Izz=6.6e-4))):
    m = Model(0, **kw)
    x0 = m.trim_straight(guess=[6.0, 0.3, -0.1])
    cl = classify(m, x0, (0, 0, 0, 0))
    sp, ph, dr = describe(cl["short_period"][0]), describe(cl["phugoid"][0]), describe(cl["dutch_roll"][0])
    sps = f"wn={sp['wn']:.1f} rad/s zeta={sp['zeta']:.2f}" if sp["kind"] == "osc" else f"real {cl['short_period'][0].real:.1f}, {cl['short_period'][1].real:.1f}"
    print(f"{label}: short period {sps}; phugoid T={ph['period']:.2f} s zeta={ph['zeta']:.3f}; roll tau={-1000/cl['roll'].real:.1f} ms; "
          f"Dutch roll T={dr['period']:.3f} s zeta={dr['zeta']:.3f}; spiral {cl['spiral'].real:+.3f}/s")
