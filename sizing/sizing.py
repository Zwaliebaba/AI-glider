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
CELL_WH_PER_G = 0.20         # small LiPo
USABLE_CHARGE = 0.80
AVIONICS_W = 0.6             # autopilot, GNSS, radio, servos

# Target mass budget in grams for the 50 cm baseline.
MASS_BUDGET_G = {
    "wing": 14, "fuselage and tail": 9, "motor, propeller, ESC": 8,
    "two servos": 4, "avionics": 10, "wiring, glue, linkages": 4, "battery": 16,
}


@dataclass(frozen=True)
class Airframe:
    name: str
    span: float      # m
    chord: float     # m, mean
    mass: float      # g
    battery: float   # g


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
    energy = a.battery * CELL_WH_PER_G * USABLE_CHARGE
    return {"v": v, "re": re, "ld": cl / cd, "sink": sink, "power": power,
            "minutes": energy / power * 60, "radius": v**2 / (G * tan(radians(30)))}


def main() -> None:
    baseline = Airframe("50 cm", 0.5, 0.10, sum(MASS_BUDGET_G.values()), MASS_BUDGET_G["battery"])
    cases = [
        (baseline, 0.0),
        (Airframe("50 cm, heavy", 0.5, 0.10, 95, 24), 0.0),
        (Airframe("80 cm", 0.8, 0.12, 130, 32), 0.0),
        (Airframe("100 cm", 1.0, 0.13, 180, 45), 0.0),
        (baseline, 2.0),  # 2 W companion computer; its mass is not included
    ]
    print(f"{'airframe':<14}{'extra W':>8} {'case':<12}{'g':>5}{'m/s':>6}{'Re':>7}"
          f"{'L/D':>6}{'sink':>6}{'W':>6}{'min':>5}{'R30 m':>7}")
    for a, extra in cases:
        for k in (OPTIMISTIC, PESSIMISTIC):
            r = size(a, k, extra)
            print(f"{a.name:<14}{extra:>8.1f} {k.name:<12}{a.mass:>5}{r['v']:>6.1f}{r['re']:>7.0f}"
                  f"{r['ld']:>6.1f}{r['sink']:>6.2f}{r['power']:>6.2f}{r['minutes']:>5.0f}{r['radius']:>7.1f}")


if __name__ == "__main__":
    main()
