#!/usr/bin/env python3
"""Claim 9: static thrust, disc size and efficiency; wings-level climb against static thrust."""
import math
from v1lib import *
set_variant()
rho = 1.225
for D in (0.10, 0.065):
    A = math.pi / 4 * D * D
    k = math.sqrt(2 * rho * A)
    print(f"disc {D*1000:.0f} mm: ideal static power for 0.75 N = {0.75**1.5/k:.2f} W; at eta 0.48: {0.75**1.5/k/0.48:.2f} W, at eta 0.30: {0.75**1.5/k/0.30:.2f} W; "
          f"static thrust from 11.1 W: eta 0.30 -> {(0.30*11.1*k)**(2/3):.3f} N, 0.48 -> {(0.48*11.1*k)**(2/3):.3f} N; from 9.75 W: {(0.30*9.75*k)**(2/3):.3f}, {(0.48*9.75*k)**(2/3):.3f} N")
c = config('50'); print("model power at rest, full throttle:", round(lib.aircraft_power(C.byref(c), 1.0, 0.0), 3), "W")
for T0 in (0.75, 0.61, 0.54, 0.45):
    a = make('50', static_thrust=T0)
    x = trim_straight(a, ctl(throttle=1), x0=[6, 0, 0.3, 0, 0, 0, 0, 0.3])
    fv = flight_values(a, x)
    print(f"static thrust {T0:.2f} N: wings-level full-throttle climb {-fv['sink']:.2f} m/s at {fv['V']:.2f} m/s")
# the model's efficiency in sizing.py's terms (battery to thrust power)
for lab, T, V in (('cruise 6.4 m/s', 0.312 * 0.75 * (1 - 6.4 / 13), 6.4), ('climb 5.57 m/s', 0.75 * (1 - 5.57 / 13), 5.57)):
    A = math.pi / 4 * 0.01
    wake = V / 2 + math.sqrt(V * V / 4 + T / (2 * rho * A))
    print(f"{lab}: thrust {T:.3f} N, T*V over drive power = {0.48 * V / wake:.3f}")
