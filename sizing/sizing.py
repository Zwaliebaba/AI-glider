#!/usr/bin/env python3
"""First-order sizing of a powered micro glider in steady level flight.

Every input is an engineering estimate, not a measurement. The optimistic and
pessimistic cases bracket the two largest unknowns at this scale: profile drag
at Re 30-50k and small-propeller efficiency. Replace them with test data.
"""
from dataclasses import dataclass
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
LI_ION = 0.26                # Wh/g, bare 18650 energy cell

# Target mass budget in grams for the 80 cm version 1 airframe.
MASS_BUDGET_G = {
    "wing": 38, "fuselage, boom and tail": 26, "motor, propeller, ESC": 12,
    "two servos": 6, "flight computer": 12, "camera and vision computer": 10,
    "GNSS antenna, pitot, wiring": 8, "battery (one 18650)": 48, "contingency": 16,
}


@dataclass(frozen=True)
class Airframe:
    name: str
    span: float      # m
    chord: float     # m, mean
    mass: float      # g
    battery: float   # g
    cell: float      # Wh/g


@dataclass(frozen=True)
class Assumptions:
    name: str
    cd_profile: float   # at Re 50k, scaled with Re^-0.5
    cd_parasite: float
    eta: float          # battery to thrust power


OPTIMISTIC = Assumptions("optimistic", 0.022, 0.012, 0.45)
PESSIMISTIC = Assumptions("pessimistic", 0.035, 0.020, 0.30)


def size(a: Airframe, k: Assumptions, payload_w: float = 0.0) -> dict:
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
    v1 = Airframe("80 cm v1", 0.8, 0.12, sum(MASS_BUDGET_G.values()), 48, LI_ION)
    cases = [
        (v1, VISION_W),
        (v1, 0.0),
        (Airframe("80 cm, LiPo", 0.8, 0.12, 176, 48, LIPO), VISION_W),
        (Airframe("50 cm, LiPo", 0.5, 0.10, 65, 16, LIPO), 0.0),
    ]
    print(f"{'airframe':<14}{'extra W':>8} {'case':<12}{'g':>5}{'m/s':>6}{'Re':>7}"
          f"{'L/D':>6}{'sink':>6}{'W':>6}{'min':>5}{'R30 m':>7}{'climb W':>9}")
    for a, extra in cases:
        for k in (OPTIMISTIC, PESSIMISTIC):
            r = size(a, k, extra)
            print(f"{a.name:<14}{extra:>8.1f} {k.name:<12}{a.mass:>5}{r['v']:>6.1f}{r['re']:>7.0f}"
                  f"{r['ld']:>6.1f}{r['sink']:>6.2f}{r['power']:>6.2f}{r['minutes']:>5.0f}{r['radius']:>7.1f}{r['climb_w']:>9.1f}")


if __name__ == "__main__":
    main()
