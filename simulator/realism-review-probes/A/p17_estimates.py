#!/usr/bin/env python3
"""p17: the hand estimates the report quotes, so that each can be recomputed. Formulas are textbook
forms written down from memory (not opened in this session); inputs are the configuration values of
sim/src/aircraft.c or, where marked ASSUMED, my own guess at a dimension the code does not hold."""
from math import pi, sqrt, acos, sin, cos, radians, degrees, exp
rho = 1.225

print("1. Strip theory roll damping of a rectangular wing: Clp = -a/6 with a = 2 pi/(1+2/AR)")
for name, AR, lat in (("50 cm", 4.545, -0.3758), ("EasyStar", 6.663, -0.4848)):
    a = 2 * pi / (1 + 2 / AR)
    print(f"   {name}: a = {a:.4f}, -a/6 = {-a/6:.4f}; lattice {lat:.4f}; elliptic lifting line -(2pi/8) AR/(AR+4) = {-(2*pi/8)*AR/(AR+4):.4f}")

print("2. Downwash gradient, DATCOM form 4.44 (KA Klambda KH)^1.19 (from memory, unverified), tail in the wing plane")
for name, AR, b, lt, code, lat in (("50 cm", 4.545, 0.50, 0.25, 0.586, 0.421), ("EasyStar", 6.663, 1.366, 0.55, 0.456, 0.360)):
    KA = 1 / AR - 1 / (1 + AR ** 1.7)
    KH = 1 / (2 * lt / b) ** (1 / 3)
    print(f"   {name}: KA {KA:.4f}, KH {KH:.3f} -> {4.44 * (KA * KH) ** 1.19:.3f}; lattice {lat:.3f}; code {code:.3f}")

print("3. Fuselage (slender body, Munk) moments. Fuselage volumes ASSUMED: 50 cm 0.40 m x 30 mm, EasyStar 0.90 m x 70 mm, fineness factor 0.9, 60% of the cylinder")
for name, L, d, S, c, b, CLa, Cnb in (("50 cm", 0.40, 0.030, 0.055, 0.11, 0.50, 4.5607, 0.0943), ("EasyStar", 0.90, 0.070, 0.28, 0.205, 1.366, 5.1358, 0.0717)):
    vol = 0.6 * pi / 4 * d * d * L
    cma = 2 * 0.9 * vol / (S * c)
    cnb = -2 * 0.9 * vol / (S * b)
    print(f"   {name}: volume {vol*1e6:.0f} cm3, dCm/dalpha +{cma:.4f} -> neutral point forward by {100*cma/CLa:.1f}% chord; dCn/dbeta {cnb:.4f} = {100*cnb/Cnb:.0f}% of the model's {Cnb}")

print("4. Propeller slipstream at the tail (momentum theory), 50 cm at 6 m/s, full throttle, 100 mm and 65 mm discs")
for D in (0.10, 0.065):
    A = pi / 4 * D * D; V = 6.0; T = 0.75 * (1 - V / 13)
    vi = (-V + sqrt(V * V + 2 * T / (rho * A))) / 2
    print(f"   D {D*1000:.0f} mm: thrust {T:.3f} N, induced speed at the disc {vi:.2f} m/s, far wake {V+2*vi:.2f} m/s, dynamic pressure ratio {((V+2*vi)/V)**2:.2f}, wake diameter {D*sqrt((V+vi)/(V+2*vi))*1000:.0f} mm")
A = pi / 4 * 0.178 ** 2; V = 7.0; T = 8 * (1 - V / 22)
vi = (-V + sqrt(V * V + 2 * T / (rho * A))) / 2
print(f"   EasyStar at 7 m/s full throttle: thrust {T:.2f} N, far wake {V+2*vi:.1f} m/s, dynamic pressure ratio {((V+2*vi)/V)**2:.2f}, wake diameter {0.178*sqrt((V+vi)/(V+2*vi))*1000:.0f} mm")

print("5. Ground effect on induced drag, factor (16h/b)^2/(1+(16h/b)^2); induced share of drag at trim from the model (k CL^2 / CD)")
for name, b, k, CL, CD, LD in (("50 cm", 0.50, 0.0824, 0.6694, 0.0980, 6.83), ("EasyStar", 1.366, 0.0562, 0.6492, 0.0663, 9.79)):
    share = k * CL * CL / CD
    for h in (0.20, 0.10, 0.05):
        f = (16 * h / b) ** 2 / (1 + (16 * h / b) ** 2)
        print(f"   {name}: wing {h*100:.0f} cm above ground: induced drag x {f:.2f}, total drag {100*share*(f-1):+.0f}% (induced share {share:.2f})")

print("6. Reaction torque of the propeller: Q/T = CP D/(2 pi CT)")
for cp, ct in ((0.04, 0.12), (0.05, 0.10), (0.045, 0.07), (0.04, 0.05)):
    print(f"   CP {cp}, CT {ct}: Q/T = {cp/(2*pi*ct):.3f} D -> {cp/(2*pi*ct)*100:.1f} mm for 100 mm, {cp/(2*pi*ct)*65:.1f} mm for 65 mm, {cp/(2*pi*ct)*178:.1f} mm for 178 mm")

print("7. Stopped two-blade propeller: drag area = blade area x CD (ASSUMED mean blade chord 12% of D, CD 1.0 broadside to 0.6 at pitch)")
for D, S in ((0.10, 0.055), (0.065, 0.055), (0.178, 0.28)):
    blade = 2 * 0.45 * D * 0.12 * D
    print(f"   D {D*1000:.0f} mm: blade area {blade*1e4:.2f} cm2 -> drag area {0.6*blade*1e4:.2f}..{1.0*blade*1e4:.2f} cm2 = CD0 +{0.6*blade/S:.4f}..+{1.0*blade/S:.4f} on wing area")

print("8. Plain flap as an angle shift (thin aerofoil theory): tau = 1 - (theta - sin theta)/pi, cos theta = 2 cf/c - 1")
for cf in (0.15, 0.20, 0.25, 0.30, 0.35, 0.40):
    th = acos(2 * cf - 1)
    tau = 1 - (th - sin(th)) / pi
    print(f"   flap chord {cf:.2f} c: tau {tau:.3f}; with a viscous factor 0.75: {0.75*tau:.3f}")

print("9. Battery voltage under load and what it does to thrust (rpm ~ voltage, thrust ~ rpm^2, zero-thrust speed ~ rpm)")
for v in (4.2, 3.9, 3.7, 3.5, 3.4, 3.3):
    print(f"   {v:.1f} V per cell: rpm x {v/4.2:.2f}, static thrust x {(v/4.2)**2:.2f}")

print("10. Air moving with the wing (apparent mass of a flat strip, rho pi (c/2)^2 per unit span; 3-D value lower)")
for name, c, b, m, Ixx in (("50 cm", 0.11, 0.50, 0.081, 0.00038), ("EasyStar", 0.205, 1.366, 0.76, 0.032)):
    mp = rho * pi * (c / 2) ** 2 * b
    print(f"   {name}: {mp*1000:.1f} g = {100*mp/m:.1f}% of the mass; in roll {mp*b*b/12:.2e} kg m2 = {100*mp*b*b/12/Ixx:.0f}% of Ixx")

print("11. Lift lag (Wagner, R. T. Jones fit 1 - 0.165 exp(-0.0455 s) - 0.335 exp(-0.3 s), s in half chords) against the roll mode")
for name, c, V, tau_code, tau_lat in (("50 cm", 0.11, 5.905, 0.021, 0.038), ("EasyStar", 0.205, 8.161, 0.030, 0.050)):
    for t in (tau_code, tau_lat):
        s = 2 * V * t / c
        print(f"   {name}: after {t*1000:.0f} ms (roll time constant) the wing has travelled {s:.1f} half chords, 2-D lift fraction {1-0.165*exp(-0.0455*s)-0.335*exp(-0.3*s):.2f}")

print("12. Flat plate normal force (Hoerner/Lindenburg form, from memory): CL at 45 deg for CD90 = 1.98 (2-D) and finite AR")
for AR in (4.545, 6.663):
    cd90 = 1.98 - 0.81 * (1 - exp(-20 / AR))
    print(f"   AR {AR}: CD90 {cd90:.2f}, CL(45) ~ {cd90*sin(radians(45))*cos(radians(45)):.2f}, CD(60) ~ {cd90*sin(radians(60))**2:.2f}; code: CL 0.80 (clamp), CD(60) 1.43")

print("13. Gyroscopic moment of the propeller, 50 cm: 100 mm propeller ASSUMED 1.0 g with radius of gyration 25 mm, 230 rev/s")
I = 0.001 * 0.025 ** 2; w = 2 * pi * 230; H = I * w
per_deg = 0.5 * rho * 6.4 ** 2 * 0.055 * 0.11 * 0.0207
print(f"   angular momentum {H:.2e} N m s; at 1 rad/s of pitch rate a yawing moment {H*1000:.2f} mN m; one degree of elevator gives {per_deg*1000:.2f} mN m in pitch, one degree of rudder {0.5*rho*6.4**2*0.055*0.50*0.0653/57.2958*1000:.2f} mN m in yaw (Cn per rad of rudder 0.0653, p02), so {H/(0.5*rho*6.4**2*0.055*0.50*0.0653/57.2958):.1f} deg of rudder")

print("14. Fin 5 cm above the centre of gravity: its share of the dihedral effect = whole aircraft minus wing alone (p02 - p04)")
for name, whole, wing in (("50 cm", -0.2721, -0.2480), ("EasyStar", -0.1569, -0.1491)):
    print(f"   {name}: {whole - wing:+.4f} = {100*(whole-wing)/whole:.0f}% of Clb")
