# Probe C4: what the standard models and the flat-terrain measurements give, against the simulator.
#  - MIL-F-8785C low-altitude Dryden model: constants as coded in JSBSim FGWinds.cpp (opened, see sources/jsbsim).
#  - Risoe smooth-terrain spectra (Hojstrup, Olesen, Larsen), neutral and unstable: constants as coded in
#    TurbSim VelocitySpectra.f90, Spec_SMOOTH (opened, see sources/turbsim). Integrated numerically here.
import numpy as np
Z0, KAPPA = 0.03, 0.4
prof = lambda z: np.log(max(z, 0.5) / Z0) / np.log(10 / Z0)

print("A. Simulator (measured by wind_stats.cpp): sigma_u = sigma_v = 0.20 W, sigma_w = 0.08 W, time constant 2.0 s")
print("   at every height and airspeed. Length the aircraft crosses in one time constant: 2 s x V.\n")

print("B. MIL-F-8785C low altitude (h < 1000 ft): sigma_w = 0.1 W20, sigma_u = sigma_v = sigma_w/(0.177+0.000823h)^0.4,")
print("   L_w = h, L_u = L_v = h/(0.177+0.000823h)^1.2 (h in ft, not below 10 ft); time constants L/V")
print("   height   sigma_u/W10 sigma_w/W10   L_u     L_w    L_u/V  L_w/V at 6.4 m/s   L_u/V  L_w/V at 8.4 m/s   sim 2 s x V: 12.8 / 16.8 m")
w20 = prof(6.096)
for z in (1.0, 2, 5, 10, 20, 30, 60, 110):
    h = max(10.0, z / 0.3048)
    shape = 0.177 + 0.000823 * h
    sw = 0.1 * w20
    su = sw / shape**0.4
    Lw = h * 0.3048
    Lu = h * 0.3048 / shape**1.2
    print(f"   {z:5.0f} m   {su:.3f}       {sw:.3f}      {Lu:6.1f}  {Lw:5.1f}   {Lu/6.4:5.1f}  {Lw/6.4:5.2f} s            {Lu/8.4:5.1f}  {Lw/8.4:5.2f} s")
print(f"   (W20/W10 = {w20:.4f} with the simulator's own logarithmic profile, z0 = 0.03 m)\n")

def smooth(z, U, ustar, zi=None, L=None, n=None):
    """One-sided spectra S(n) per Hz at a fixed point, TurbSim Spec_SMOOTH."""
    e1, e2 = 5/3, 2/3
    if L is None:   # neutral
        f = n * z / U
        norm = ustar**2 / n * f
        return norm * 79 / (1 + 263 * f**e1), norm * 13 / (1 + 32 * f**e1), norm * 3.5 / (1 + 8.6 * f**e1)
    zil = (-zi / L)**e2
    hz = z / zi
    hz2 = (1 - hz)**2
    uden, vden = 1 + 15 * hz, 1 + 2.8 * hz
    fi, f = n * zi / U, n * z / U
    us = ustar**2 / n
    fr = f / uden
    su = (0.5 * fi / (1 + 2.2 * fi**e1) * zil + 105 * fr / (1 + 33 * fr)**e1 * hz2 / uden**e2) * us
    fr = f / vden
    sv = (0.95 * fi / (1 + 2.0 * fi)**e1 * zil + 17 * fr / (1 + 9.5 * fr)**e1 * hz2 / vden**e2) * us
    tn = np.sqrt((f**2 + (0.3 * hz)**2) / (f**2 + 0.0225))
    sw = (tn * 0.95 * fi / (1 + 2.0 * fi)**e1 * zil + 2.0 * f / (1 + 5.3 * f**e1) * hz2) * us
    return su, sv, sw

def stats(z, W10, H=0.0, zi=1000.0, V=6.4):
    ustar = KAPPA * W10 / np.log(10 / Z0)          # neutral value, also used as a first guess when unstable
    U = W10 * prof(z)
    n = np.logspace(-6, 3, 200001)
    if H > 0:
        L = -ustar**3 * 290 * 1.2 * 1005 / (KAPPA * 9.81 * H)
        S = smooth(z, U, ustar, zi, L, n)
        wstar = (9.81 / 290 * H / (1.2 * 1005) * zi)**(1/3)
    else:
        L, wstar = None, 0.0
        S = smooth(z, U, ustar, n=n)
    out = []
    for s in S:
        var = np.trapezoid(s, n)
        # the aircraft crosses the frozen pattern at V instead of U: frequencies scale with V/U.
        # share of the variance slower than 20 s as the aircraft sees it, and the period at the peak of n S(n)
        seen = n * V / U
        slow = np.trapezoid(s[seen < 1/20], n[seen < 1/20]) / var
        peak = 1 / seen[np.argmax(n * s)]
        out.append((np.sqrt(var), slow, peak))
    return ustar, L, wstar, out

print("C. Flat homogeneous terrain, measured spectra (Risoe smooth-terrain model), u* from the same logarithmic profile")
print("   'slow' = share of the variance in fluctuations longer than 20 s as the glider meets them at 6.4 m/s; 'peak' = their period at the peak of n S(n)")
print("   case                               z     sigma_u  sigma_v  sigma_w m/s  | per W10: u     v     w    | sim: 0.20 0.20 0.08 | w: slow  peak  | u: slow  peak")
for label, W10, H in (("neutral, W10 = 2", 2, 0), ("neutral, W10 = 4", 4, 0), ("neutral, W10 = 6", 6, 0),
                      ("sunny, H = 100 W/m2, W10 = 2", 2, 100), ("sunny, H = 200 W/m2, W10 = 2", 2, 200),
                      ("sunny, H = 200 W/m2, W10 = 4", 4, 200), ("sunny, H = 100 W/m2, W10 = 1", 1, 100)):
    for z in (2, 10, 30, 60, 100):
        ustar, L, wstar, o = stats(z, W10, H)
        extra = f" L = {L:6.1f} m, w* = {wstar:.2f}" if H else ""
        print(f"   {label:32s} {z:4d} m   {o[0][0]:.3f}    {o[1][0]:.3f}    {o[2][0]:.3f}       |  {o[0][0]/W10:.3f} {o[1][0]/W10:.3f} {o[2][0]/W10:.3f}  |"
              f"  sim {0.2*W10:.2f} {0.2*W10:.2f} {0.08*W10:.2f} | {o[2][1]*100:3.0f}% {o[2][2]:6.1f} s | {o[0][1]*100:3.0f}% {o[0][2]:6.1f} s{extra if z == 2 else ''}")
print("\nD. The simulator's first-order process with 2 s: share of the variance longer than 20 s = (2/pi) atan(2 pi (1/20) 2) =",
      f"{2/np.pi*np.arctan(2*np.pi/20*2)*100:.0f}%; peak of n S(n) at a period of 2 pi 2 = {2*np.pi*2:.1f} s")
