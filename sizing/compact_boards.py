#!/usr/bin/env python3
"""How small the electronics of the 50 cm glider can get, and what that does for the aircraft.

    python3 sizing/compact_boards.py [drawing.svg]

Part sizes come from datasheets where they exist; the rest are estimates.
Every version has parts on both sides of a 0.8 mm board.
"""
import sys

from layout_50cm import COMPUTER, COMPUTER_PARTS, SUPERVISOR, SUPERVISOR_PARTS, board
from sizing import (LIPO, LIPO_HV, MASS_BUDGET_50_G, OPTIMISTIC, PESSIMISTIC, SMALL_PROPELLER, VISION_W,
                    Airframe, size)

PART_G = 0.0025     # g of components per mm^2, as in layout_50cm.py

# The same functions with smaller parts, mm^2. Cables still plug in, so nothing needs soldering.
COMPUTER_SMALL = {
    "STM32N657, 8 x 8 mm BGA": 64, "STM32H743, 7 x 7 mm BGA": 49,
    "program memory for the STM32N6": 16, "memory for flight logs": 16,
    "inertial sensor, compass, barometer": 16, "GNSS receiver MAX-M10S": 98,
    "airspeed sensor": 40, "voltage converters and coils": 60,
    "camera plug": 20, "plug for the cable to the supervisor": 25, "antenna plug": 9,
    "110 capacitors and resistors, 0201": 110, "crystals": 8, "programming pads": 30,
}
SUPERVISOR_SMALL = {
    "STM32G0B1, 5 x 5 mm": 25, "voltage converter and coil": 20, "5 V converter for the receiver": 15,
    "plugs for two servos, motor, receiver, battery": 105, "35 capacitors and resistors, 0201": 35,
    "three lights": 3, "programming pads": 20,
}
# A Volantex Ranger 600 without its motor, servos and electronics. The makers list 60 g complete;
# subtracting estimates for battery, motor, three servos, circuit board and wires leaves about 34 g.
# Its wing area is not published: 0.6 x 0.09 m is a guess. Its 65 mm propeller loses about another 10 %.
RANGER_SHELL_G, RANGER_CHORD, RANGER_DRIVE = 34, 0.09, 0.9
SERVOS_G, CAMERA_G, OTHER_G = 4.6, 1.5, 5      # other: receiver, GNSS antenna, airspeed probe, wiring

LINK_PLUG = 25                          # one at each end of the cable
FLIGHT_PROCESSOR = 49 + 10 + 25 + 3     # STM32H743 with its converter, passives and crystal
FINEST_PACKAGES = -(64 - 36) - (25 - 10) - 2 * (16 - 10)   # contacts 0.4 mm apart, needs laser-drilled holes
RECEIVER_AND_MOTOR_CONTROLLER = 80 + 120 - 2 * 21           # added on board, two plugs less

computer, supervisor = sum(COMPUTER_SMALL.values()), sum(SUPERVISOR_SMALL.values())
one_board = computer - LINK_PLUG + supervisor

# Name, then for each board its size, parts area and layers.
VERSIONS = [
    ("A  design until now", [(COMPUTER, sum(COMPUTER_PARTS.values()), 6),
                             (SUPERVISOR, sum(SUPERVISOR_PARTS.values()), 4)]),
    ("B  two boards, smaller parts", [((26, 22), computer, 6), ((21, 12), supervisor + LINK_PLUG, 4)]),
    ("C  one board", [((35, 22), one_board, 6)]),
    ("D  C without flight processor", [((31, 22), one_board - FLIGHT_PROCESSOR, 6)]),
    ("E  D with the finest packages", [((28, 22), one_board - FLIGHT_PROCESSOR + FINEST_PACKAGES, 6)]),
    ("F  C + receiver, motor controller", [((42, 22), one_board + RECEIVER_AND_MOTOR_CONTROLLER, 6)]),
]


def evaluate(boards):
    results = [board(outline, {"all": parts}, layers, PART_G) for outline, parts, layers in boards]
    return sum(w * h for (w, h), _, _ in boards), max(fill for fill, _ in results), sum(m for _, m in results)


def aircraft(span, chord, electronics_g):
    """Wing mass grows with span^1.3 at equal chord; pod, boom and tail in proportion to wing area."""
    m = dict(MASS_BUDGET_50_G)
    area = span * chord / (0.5 * 0.11)
    m["wing"] *= (span / 0.5) ** 1.3 * chord / 0.11
    m["pod, boom and tail"] *= 0.5 + 0.5 * area
    m["computer"], m["supervisor"] = electronics_g, 0.0
    return Airframe(f"{span * 100:.0f} cm", span, chord, sum(m.values()), 22, LIPO_HV, SMALL_PROPELLER)


def ranger(electronics_g, drive_g, battery_g, cell):
    total = RANGER_SHELL_G + SERVOS_G + CAMERA_G + OTHER_G + electronics_g + drive_g + battery_g
    return Airframe("Ranger 600", 0.6, RANGER_CHORD, total, battery_g, cell, SMALL_PROPELLER * RANGER_DRIVE)


def draw(path):
    k, gap, x, out = 7.0, 60.0, 30.0, []
    shapes = [
        ("Board 1", "48 x 36 mm, ordered,", "for the EasyStar 3", [("supervisor", 48, 36, "#6a9fd8")]),
        ("Compact design until now", "44 x 24 and 22 x 24 mm", "", [("computer", 44, 24, "#6fb583"),
                                                                    ("supervisor", 22, 24, "#6a9fd8")]),
        ("Proposal", "35 x 22 mm: supervisor, flight", "and vision computer", [("all in one", 35, 22, "#f4c36a")]),
        ("E-flite UMX unit", "35 x 25 mm: receiver, gyro", "and motor controller", [("brick", 35, 25, "#ccc")]),
    ]
    for title, line1, line2, boards in shapes:
        out.append(f'<text x="{x}" y="36" font-size="19" font-weight="bold">{title}</text>'
                   f'<text x="{x}" y="60" font-size="16">{line1}</text><text x="{x}" y="80" font-size="16">{line2}</text>')
        y = 100.0
        for label, w, h, fill in boards:
            out.append(f'<rect x="{x}" y="{y}" width="{w * k}" height="{h * k}" rx="8" fill="{fill}" stroke="#444"/>'
                       f'<text x="{x + w * k / 2}" y="{y + h * k / 2 + 6}" font-size="17" '
                       f'text-anchor="middle">{label}</text>')
            y += h * k + 14
        x += max(b[1] for b in boards) * k + gap
    with open(path, "w", encoding="utf-8") as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {x:.0f} 480" width="{x:.0f}" height="480" '
                f'font-family="Helvetica, Arial, sans-serif" fill="#222"><rect width="{x:.0f}" height="480" '
                f'fill="#fff"/>' + "".join(out) + "</svg>\n")


def main():
    mass = {}
    for name, boards in VERSIONS:
        area, fill, grams = evaluate(boards)
        mass[name[0]] = grams
        outline = " + ".join(f"{w} x {h}" for (w, h), _, _ in boards)
        print(f"{name:<35}{outline:<18}{area:>5} mm^2  {100 * fill:>3.0f} % covered  {grams:.1f} g")
    print(f"\n{'':<24}{'g':>5}{'m/s':>6}{'stall':>7}{'min':>10}")
    # The first row keeps the masses of the published budget.
    now = Airframe("50 cm", 0.5, 0.11, sum(MASS_BUDGET_50_G.values()), 22, LIPO_HV, SMALL_PROPELLER)
    for label, a in (("50 cm, version A", now), ("50 cm, version C", aircraft(0.5, 0.11, mass["C"])),
                     ("50 cm, version D", aircraft(0.5, 0.11, mass["D"])),
                     ("60 cm, version A", aircraft(0.6, 0.11, 7.5)),
                     ("60 cm, version C", aircraft(0.6, 0.11, mass["C"])),
                     ("40 cm, version C", aircraft(0.4, 0.10, mass["C"])),
                     ("Ranger as sold", Airframe("", 0.6, RANGER_CHORD, 60, 10, LIPO)),
                     ("Ranger, C, one cell", ranger(mass["C"], 8, 22, LIPO_HV)),
                     # Two 450 mAh cells of 26 g; 1 g more for a 5 V converter.
                     ("Ranger, C, two cells", ranger(mass["C"], 9, 26, 0.128))):
        good, bad = (size(a, k, VISION_W) for k in (OPTIMISTIC, PESSIMISTIC))
        minutes = "" if "as sold" in label else f"{bad['minutes']:>5.0f}-{good['minutes']:.0f}"   # ours use more power
        print(f"{label:<24}{a.mass:>5.0f}{good['v']:>6.1f}{good['v'] / 1.25:>7.1f}{minutes}")
    if len(sys.argv) > 1:
        draw(sys.argv[1])


if __name__ == "__main__":
    main()
