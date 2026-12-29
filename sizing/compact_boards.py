#!/usr/bin/env python3
"""How small the electronics of the final glider can get. Version C is the chosen one.

This estimate is older than the front board, which now holds the camera, airspeed sensor and compass.
See Design/small-board/split.md.

    python3 sizing/compact_boards.py [drawing.svg]

Part sizes come from datasheets where they exist; the rest are estimates.
Every version has parts on both sides of a 0.8 mm board.
"""
import sys

PART_G = 0.0025     # g of components per mm^2
BOARD = (35, 22)    # the chosen outline, mm

# The earlier design: two boards joined by a cable. Area of each part with its own solder pads, mm^2.
COMPUTER, SUPERVISOR = (44, 24), (22, 24)
COMPUTER_PARTS = {
    "STM32N657, 8 x 8 mm BGA": 64, "STM32H743, 7 x 7 mm BGA": 49,
    "program memory for the STM32N6": 48, "memory for flight logs": 48,
    "inertial sensor, compass, barometer": 16, "GNSS receiver MAX-M10S": 98,
    "airspeed sensor": 40, "voltage converters and coils": 100,
    "camera plug": 30, "five small cable plugs": 125, "antenna plug": 9,
    "110 capacitors and resistors": 220, "crystals": 20, "test points": 60,
}
SUPERVISOR_PARTS = {
    "STM32G0B1, 5 x 5 mm": 25, "voltage converter and coil": 30, "5 V converter for the receiver": 25,
    "seven small cable plugs": 175, "35 capacitors and resistors": 70, "three lights": 6,
    "programming pads": 40,
}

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
    "plugs for three servos, motor, receiver, battery": 126, "35 capacitors and resistors, 0201": 35,
    "three lights": 3, "programming pads": 20,
}
LINK_PLUG = 25                          # one at each end of the cable
FLIGHT_PROCESSOR = 49 + 10 + 25 + 3     # STM32H743 with its converter, passives and crystal
FINEST_PACKAGES = -(64 - 36) - (25 - 10) - 2 * (16 - 10)   # contacts 0.4 mm apart, needs laser-drilled holes
RECEIVER_AND_MOTOR_CONTROLLER = 80 + 120 - 2 * 21           # added on board, two plugs less

computer, supervisor = sum(COMPUTER_SMALL.values()), sum(SUPERVISOR_SMALL.values())
one_board = computer - LINK_PLUG + supervisor

# Name, then for each board its size, parts area and layers.
VERSIONS = [
    ("A  earlier design", [(COMPUTER, sum(COMPUTER_PARTS.values()), 6),
                             (SUPERVISOR, sum(SUPERVISOR_PARTS.values()), 4)]),
    ("B  two boards, smaller parts", [((26, 22), computer, 6), ((21, 12), supervisor + LINK_PLUG, 4)]),
    ("C  one board, chosen", [(BOARD, one_board, 6)]),
    ("D  C without flight processor", [((31, 22), one_board - FLIGHT_PROCESSOR, 6)]),
    ("E  D with the finest packages", [((28, 22), one_board - FLIGHT_PROCESSOR + FINEST_PACKAGES, 6)]),
    ("F  C + receiver, motor controller", [((42, 22), one_board + RECEIVER_AND_MOTOR_CONTROLLER, 6)]),
]


def board(size, parts, layers, extra_g):
    """Fill as a fraction of both sides, and mass in grams at 0.8 mm thickness."""
    area = size[0] * size[1]
    laminate = area * 0.8 * 1.85e-3
    copper = area * layers * 0.035 * 0.6 * 8.96e-3   # 60 % of each layer is copper
    return sum(parts.values()) / (2 * area), laminate + copper + sum(parts.values()) * extra_g


def evaluate(boards):
    results = [board(outline, {"all": parts}, layers, PART_G) for outline, parts, layers in boards]
    return sum(w * h for (w, h), _, _ in boards), max(fill for fill, _ in results), sum(m for _, m in results)


def draw(path):
    k, gap, x, out = 7.0, 60.0, 30.0, []
    shapes = [
        ("Board 1", "48 x 36 mm, ordered,", "for the bench", [("supervisor", 48, 36, "#6a9fd8")]),
        ("Earlier compact design", "44 x 24 and 22 x 24 mm", "", [("computer", 44, 24, "#6fb583"),
                                                                    ("supervisor", 22, 24, "#6a9fd8")]),
        ("Chosen design", "35 x 22 mm with all processors,", "17 x 22 mm in the nose", [("main board", 35, 22, "#f4c36a"),
                                                                                   ("front board", 17, 22, "#d9b3e6")]),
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
    for name, boards in VERSIONS:
        area, fill, grams = evaluate(boards)
        outline = " + ".join(f"{w} x {h}" for (w, h), _, _ in boards)
        print(f"{name:<35}{outline:<18}{area:>5} mm^2  {100 * fill:>3.0f} % covered  {grams:.1f} g")
    if len(sys.argv) > 1:
        draw(sys.argv[1])


if __name__ == "__main__":
    main()
