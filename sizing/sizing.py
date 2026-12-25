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

LIPO = 0.14                  # Wh/g, small pack including wiring
LIPO_HV = 0.17               # Wh/g, 1100 mAh pack of 22 g at an average 3.7 V, less wiring
LI_ION = 0.26                # Wh/g, bare 18650 energy cell

# Mass budget in grams of the 80 cm version, which was dropped. Kept for comparison.
MASS_BUDGET_G = {
    "wing": 38, "fuselage, boom and tail": 26, "motor, propeller, ESC": 12,
    "two servos": 6, "flight computer": 12, "camera and vision computer": 10,
    "GNSS antenna, pitot, wiring": 8, "battery (one 18650)": 48, "contingency": 16,
}

# The 50 cm glider we are building. See Design/glider-50cm.md.
MASS_BUDGET_50_G = {
    "wing": 17, "pod, boom and tail": 10, "motor, propeller, ESC": 8,
    "two servos": 3, "computer": 5.5, "supervisor": 2, "camera": 1.5,
    "receiver, GNSS antenna, pitot, wiring": 5, "battery (1100 mAh LiPo)": 22, "contingency": 7,
}
SMALL_PROPELLER = 0.87       # efficiency of a 10 cm propeller relative to a 15 cm one


@dataclass(frozen=True)
class Airframe:
    name: str
    span: float      # m
    chord: float     # m, mean
    mass: float      # g
    battery: float   # g
    cell: float      # Wh/g
    drive: float = 1.0  # drive efficiency relative to the 80 cm version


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
    large = Airframe("80 cm", 0.8, 0.12, sum(MASS_BUDGET_G.values()), 48, LI_ION)
    small = Airframe("50 cm", 0.5, 0.11, sum(MASS_BUDGET_50_G.values()), 22, LIPO_HV, SMALL_PROPELLER)
    cases = [
        (small, VISION_W),
        (small, 0.0),
        (large, VISION_W),
        (large, 0.0),
        (Airframe("80 cm, LiPo", 0.8, 0.12, 176, 48, LIPO), VISION_W),
        # The 80 cm version with the compact boards, which are 13 g lighter.
        (Airframe("80 cm, compact", 0.8, 0.12, 163, 48, LI_ION), VISION_W),
        # An 18650 weighs 26 g more, plus 3 g for a stronger motor and wing.
        (replace(small, name="50 cm, 18650", mass=small.mass + 29, battery=48, cell=LI_ION), VISION_W),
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
