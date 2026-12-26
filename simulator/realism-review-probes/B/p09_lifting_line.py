# Independent check of the strip model's antisymmetric loadings with Prandtl's lifting line (rectangular wing,
# section slope 2*pi as the model assumes). The model gives every panel the lift slope of the whole wing in
# symmetric flight, a = 2*pi/(1+2/AR); lifting line lets the induced angle follow the actual loading.
import math, numpy as np

def lifting_line(AR, alpha_of_eta, N=400, a0=2 * math.pi):
    """rectangular wing; alpha_of_eta(eta) with eta = y/(b/2) in [-1,1]. Returns CL, Cl (roll, positive = right wing down)."""
    th = (np.arange(1, N + 1) - 0.5) * math.pi / N          # collocation
    eta = np.cos(th)
    mu = a0 / (4 * AR)                                        # a0*c/(4b)
    n = np.arange(1, N + 1)
    M = np.sin(np.outer(th, n)) * (np.sin(th)[:, None] + mu * n[None, :])
    rhs = mu * np.array([alpha_of_eta(e) for e in eta]) * np.sin(th)
    A = np.linalg.solve(M, rhs)
    CL = math.pi * AR * A[0]
    Cl = -math.pi * AR * A[1] / 4                             # lift on the right wing (eta>0) rolls left (negative)
    return CL, Cl

for name, AR, g1, g2 in (("50 cm", 0.50 / 0.11, 4, 16), ("EasyStar", 1.366 / 0.205, 4, 8)):
    a = 2 * math.pi / (1 + 2 / AR)
    CL, _ = lifting_line(AR, lambda e: 1.0)
    # roll damping: alpha = +p*y/V on the right wing going down -> per unit pb/2V: alpha = eta
    _, Clp = lifting_line(AR, lambda e: e)
    strip_clp = -a / 6
    # aileron on the outer half: alpha = -tau*delta on the right, +tau*delta on the left, tau = 0.35 (per unit delta)
    _, Clda = lifting_line(AR, lambda e: (-0.35 if e > 0.5 else 0.35 if e < -0.5 else 0.0))
    strip_clda = 0.35 * a * (1 - 0.25) / 4                    # (1/(S b)) * 2 * a*tau * c * int_{b/4}^{b/2} y dy
    # dihedral effect: sideslip beta raises alpha by beta*Gamma on the windward (right, for beta>0) wing
    G1, G2 = math.radians(g1), math.radians(g2)
    _, Clb = lifting_line(AR, lambda e: (G1 if abs(e) < 0.5 else G2) * (1 if e > 0 else -1))
    strip_clb = -a * (G1 * 0.25 + G2 * 0.75) / 4
    print(f"{name}: AR={AR:.3f}")
    print(f"   lift slope: lifting line {CL:.3f} /rad, model {a:.3f} /rad, ratio {CL/a:.3f}")
    print(f"   roll damping Clp: lifting line {Clp:.3f}, strip with the model's slope {strip_clp:.3f}, ratio {Clp/strip_clp:.3f}")
    print(f"   aileron Cl_da: lifting line {Clda:.4f} /rad, strip {strip_clda:.4f} /rad, ratio {Clda/strip_clda:.3f}")
    print(f"   dihedral effect Cl_beta: lifting line {Clb:.4f} /rad, strip {strip_clb:.4f} /rad, ratio {Clb/strip_clb:.3f}")
    print(f"   elliptic-wing closed form for the first antisymmetric mode: (1+2/AR)/(1+4/AR) = {(1+2/AR)/(1+4/AR):.3f}")
