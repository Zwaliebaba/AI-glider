#!/usr/bin/env python3
"""First-order sizing of a powered micro glider in steady level flight.

Every input is an engineering estimate, not a measurement. The optimistic and
pessimistic cases bracket the two largest unknowns at this scale: profile drag
at Re 30-50k and small-propeller efficiency. Replace them with test data.
"""
from dataclasses import dataclass, replace
from math import pi, radians, sqrt, tan

RHO, MU, G = 1.225, 1.81e-5, 9.81  # ISA sea level
CL_MAX = 0.95
STALL_MARGIN = 1.25          # cruise speed / stall speed
OSWALD = 0.85
USABLE_CHARGE = 0.80
AVIONICS_W = 0.6             # flight computer, GNSS, radio, servos
VISION_W = 0.75              # upper figure published for the OpenMV N6
CLIMB_RATE = 2.0             # m/s, used to size the motor

LIPO_HV = 0.17               # Wh/g, 1100 mAh pack of 22 g at an average 3.7 V, less wiring
LIPO_2S = 0.128              # Wh/g, two 450 mAh cells

# The final glider: a Volantex Ranger 600 stripped to its foam, with our own electronics and motor.
# The makers list 60 g complete. Subtracting estimates for battery, motor, three servos, circuit
# board and wires leaves about 34 g for the shell. See Design/small-glider.md.
MASS_BUDGET_G = {
    "foam shell with tail": 34, "motor, propeller, ESC": 8, "three servos": 4.6,
    "electronics board": 4, "camera": 1.5, "receiver, GNSS antenna, pitot, wiring": 5,
    "battery (1100 mAh LiPo)": 22, "contingency": 6,
}
RANGER_CHORD = 0.09          # m, a guess: the wing area is not published
RANGER_PROPELLER = 0.9       # efficiency of its 65 mm propeller relative to a 10 cm one

# Our own 50 cm glider, which was dropped. The simulator still flies it, because its size and mass
# are close to those of the Ranger 600 until that one has been measured.
MASS_BUDGET_50_G = 81
SMALL_PROPELLER = 0.87       # efficiency of a 10 cm propeller relative to a 15 cm one


@dataclass(frozen=True)
class Airframe:
    name: str
    span: float      # m
    chord: float     # m, mean
    mass: float      # g
    battery: float   # g
    cell: float      # Wh/g
    drive: float = 1.0  # drive efficiency relative to a 15 cm propeller


@dataclass(frozen=True)
class Assumptions:
    name: str
    cd_profile: float   # at Re 50k, scaled with Re^-0.5
    cd_parasite: float
    eta: float          # battery to thrust power


OPTIMISTIC = Assumptions("optimistic", 0.022, 0.012, 0.45)
PESSIMISTIC = Assumptions("pessimistic", 0.035, 0.020, 0.30)


def size(a: Airframe, k: Assumptions, payload_w: float = 0.0) -> dict:
    k = replace(k, eta=k.eta * a.drive)
    area = a.span * a.chord
    weight = a.mass / 1000 * G
    cl = CL_MAX / STALL_MARGIN**2
    v = sqrt(2 * weight / (RHO * area * cl))
    re = RHO * v * a.chord / MU
    cd = (k.cd_profile * (re / 50e3) ** -0.5 + k.cd_parasite
          + cl**2 / (pi * a.span / a.chord * OSWALD))
    sink = v * cd / cl
    power = weight * sink / k.eta + AVIONICS_W + payload_w
    energy = a.battery * a.cell * USABLE_CHARGE
    return {"v": v, "re": re, "ld": cl / cd, "sink": sink, "power": power,
            "minutes": energy / power * 60,
            "climb_w": weight * (sink + CLIMB_RATE) / k.eta + AVIONICS_W + payload_w,
            "radius": v**2 / (G * tan(radians(30)))}


def main() -> None:
    ranger = Airframe("Ranger 600", 0.6, RANGER_CHORD, sum(MASS_BUDGET_G.values()), 22, LIPO_HV,
                      SMALL_PROPELLER * RANGER_PROPELLER)
    cases = [
        (ranger, VISION_W),
        (ranger, 0.0),
        # Two 450 mAh cells of 26 g, and 1 g for a 5 V converter.
        (replace(ranger, name="two cells", mass=ranger.mass + 5, battery=26, cell=LIPO_2S), VISION_W),
        (replace(ranger, name="narrow wing", chord=0.08), VISION_W),
        (replace(ranger, name="wide wing", chord=0.10), VISION_W),
        (Airframe("our own 50 cm", 0.5, 0.11, MASS_BUDGET_50_G, 22, LIPO_HV, SMALL_PROPELLER), VISION_W),
    ]
    print(f"{'airframe':<15}{'extra W':>8} {'case':<12}{'g':>5}{'m/s':>6}{'Re':>7}"
          f"{'L/D':>6}{'sink':>6}{'W':>6}{'min':>5}{'R30 m':>7}{'climb W':>9}")
    for a, extra in cases:
        for k in (OPTIMISTIC, PESSIMISTIC):
            r = size(a, k, extra)
            print(f"{a.name:<15}{extra:>8.1f} {k.name:<12}{a.mass:>5.0f}{r['v']:>6.1f}{r['re']:>7.0f}"
                  f"{r['ld']:>6.1f}{r['sink']:>6.2f}{r['power']:>6.2f}{r['minutes']:>5.0f}{r['radius']:>7.1f}{r['climb_w']:>9.1f}")


if __name__ == "__main__":
    main()
