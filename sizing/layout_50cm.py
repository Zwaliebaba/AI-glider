#!/usr/bin/env python3
"""Board area, board mass and balance of the 50 cm version, and its drawing.

    python3 sizing/layout_50cm.py [drawing.svg]

Part sizes come from datasheets where they exist; the rest are estimates.
"""
import sys

from sizing import MASS_BUDGET_50_G

# Millimetres. Boards lie flat in the pod, one behind the other.
COMPUTER = (44, 24)
SUPERVISOR = (22, 24)
BATTERY = (56, 26, 8)
CHORD, SPAN, TAIL_ARM, POD_WIDTH, POD_HEIGHT = 110, 500, 250, 34, 26
QUARTER_CHORD_AHEAD_OF_CG = 6   # as in aircraft_50cm_config()

# Area of each part with its own solder pads, mm^2.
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


def board(size, parts, layers, extra_g):
    """Fill as a fraction of both sides, and mass in grams at 0.8 mm thickness."""
    area = size[0] * size[1]
    laminate = area * 0.8 * 1.85e-3
    copper = area * layers * 0.035 * 0.6 * 8.96e-3   # 60 % of each layer is copper
    return sum(parts.values()) / (2 * area), laminate + copper + sum(parts.values()) * extra_g


def balance(nose):
    """Centre of gravity in mm forward of the wing's quarter chord; the pod's nose is at `nose`."""
    m = MASS_BUDGET_50_G
    front = nose - 12                       # behind the motor
    computer = front - BATTERY[0] - 2 - COMPUTER[0] / 2
    supervisor = computer - COMPUTER[0] / 2 - 4 - SUPERVISOR[0] / 2
    items = [
        (m["motor, propeller, ESC"], nose - 4), (m["battery (1100 mAh LiPo)"], front - BATTERY[0] / 2),
        (m["computer"], computer), (m["supervisor"], supervisor), (m["camera"], front - BATTERY[0] - 10),
        (m["two servos"], supervisor - 20), (m["receiver, GNSS antenna, pitot, wiring"], -20),
        (m["contingency"], -10), (m["wing"], -0.17 * CHORD),
        (5.5, nose - 75), (2.0, -150), (2.5, -TAIL_ARM),   # pod, boom, tail
    ]
    total = sum(mass for mass, _ in items)
    return sum(mass * x for mass, x in items) / total, computer, supervisor


def nose_position():
    low, high = 0.0, 200.0
    for _ in range(50):
        middle = (low + high) / 2
        if balance(middle)[0] < -QUARTER_CHORD_AHEAD_OF_CG:
            low = middle
        else:
            high = middle
    return low


def draw(path, nose):
    _, computer, supervisor = balance(nose)
    out = []
    scale = 1.7

    def rect(x, y, w, h, fill, r=0.0, stroke="#444"):
        out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r}" fill="{fill}" '
                   f'stroke="{stroke}" stroke-width="0.6"/>')

    def text(x, y, words, size=9.0, anchor="start", color="#222", weight="normal"):
        out.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{color}" '
                   f'font-weight="{weight}">{words}</text>')

    def line(x1, y1, x2, y2, color="#444", width=0.6, dash=""):
        out.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{color}" '
                   f'stroke-width="{width}"{f" stroke-dasharray={chr(34)}{dash}{chr(34)}" if dash else ""}/>')

    # Top view: nose up, quarter chord at y = 0 of this view.
    cx, qy = 270, 110
    text(20, 24, "Top view", 12, weight="bold")
    rect(cx - 2.5, qy + 60, 5, TAIL_ARM - 50, "#888")
    rect(cx - SPAN / 2, qy - CHORD / 4, SPAN, CHORD, "#eef3f8", 6)
    for side in (-1, 1):
        x = cx + side * SPAN / 4
        line(x, qy - CHORD / 4, x, qy + CHORD * 0.75, "#9ab", 0.6, "4 3")
    tail_chord, tail_span = 56, 224
    rect(cx - tail_span / 2, qy + TAIL_ARM - tail_chord / 4, tail_span, tail_chord, "#eef3f8", 4)
    line(cx - tail_span / 2, qy + TAIL_ARM + tail_chord * 0.35, cx + tail_span / 2,
         qy + TAIL_ARM + tail_chord * 0.35, "#9ab")
    rect(cx - POD_WIDTH / 2, qy - nose, POD_WIDTH, 150, "#ffffff", 10)
    line(cx - 50, qy - nose - 4, cx + 50, qy - nose - 4, "#444", 2.5)
    front = nose - 12
    rect(cx - 13, qy - front, 26, BATTERY[0], "#f4c36a")
    rect(cx - 12, qy - computer - COMPUTER[0] / 2, 24, COMPUTER[0], "#6fb583")
    rect(cx - 12, qy - supervisor - SUPERVISOR[0] / 2, 24, SUPERVISOR[0], "#6a9fd8")
    line(cx, qy - computer + COMPUTER[0] / 2, cx, qy - supervisor - SUPERVISOR[0] / 2, "#c33", 2)
    line(cx - SPAN / 2, qy + 122, cx + SPAN / 2, qy + 122)
    text(cx - 150, qy + 134, "500 mm", 10, "middle")
    text(cx + SPAN / 2 - 6, qy + 72, "wing chord 110 mm", 9, "end")
    line(cx + 125, qy, cx + 125, qy + TAIL_ARM)
    text(cx + 130, qy + 190, "250 mm", 10)
    gx = cx + 26
    out.append(f'<circle cx="{gx}" cy="{qy + QUARTER_CHORD_AHEAD_OF_CG}" r="3.2" fill="#c33"/>')
    text(gx + 6, qy + QUARTER_CHORD_AHEAD_OF_CG + 3, "balance point", 9)

    # Inside of the pod at twice the size.
    k, left, top = 2.0, 560.0, 60.0
    text(left, 24, "Inside the pod, at twice the scale", 12, weight="bold")
    rect(left, top, POD_WIDTH * k + 0, 150 * k, "#fff", 18)

    def inside(x_front, length, width, fill, title, detail):
        y = top + (nose - x_front) * k
        rect(left + (POD_WIDTH - width) / 2 * k, y, width * k, length * k, fill, 2)
        text(left + POD_WIDTH * k + 14, y + length * k / 2 - 2, title, 11, weight="bold")
        text(left + POD_WIDTH * k + 14, y + length * k / 2 + 11, detail, 9.5)

    inside(nose, 10, 14, "#bbb", "Motor and controller", "8 g with the 10 cm folding propeller")
    inside(front, BATTERY[0], BATTERY[1], "#f4c36a", "Battery", "1100 mAh, 56 x 26 x 8 mm, 22 g")
    inside(computer + COMPUTER[0] / 2, COMPUTER[0], COMPUTER[1], "#6fb583", "Computer",
           "flight and vision, 44 x 24 mm, about 5 g")
    inside(supervisor + SUPERVISOR[0] / 2, SUPERVISOR[0], SUPERVISOR[1], "#6a9fd8", "Supervisor",
           "22 x 24 mm, about 2 g")
    cable = top + (nose - computer + COMPUTER[0] / 2) * k
    line(left + 34, cable - 5, left + 34, cable + 13, "#c33", 3)
    text(left + 14, top + 150 * k + 18, "red: the cable between the two boards", 9.5, color="#c33")
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 850 440" width="{850 * scale:.0f}" '
           f'height="{440 * scale:.0f}" font-family="Helvetica, Arial, sans-serif">'
           f'<rect width="850" height="440" fill="#fff"/>' + "".join(out) + "</svg>\n")
    with open(path, "w", encoding="utf-8") as f:
        f.write(svg)


def main():
    for name, size, parts, layers in (("computer", COMPUTER, COMPUTER_PARTS, 6),
                                      ("supervisor", SUPERVISOR, SUPERVISOR_PARTS, 4)):
        fill, mass = board(size, parts, layers, 0.0025)
        print(f"{name:<11} {size[0]} x {size[1]} mm, {layers} layers, {100 * fill:.0f} % of both sides "
              f"covered by parts, {mass:.1f} g")
    nose = nose_position()
    _, computer, supervisor = balance(nose)
    print(f"balances with the pod's nose {nose:.0f} mm ahead of the quarter chord; "
          f"supervisor ends {nose - supervisor + SUPERVISOR[0] / 2:.0f} mm behind the nose")
    # Two boards beside each other instead of behind each other: a wider, shorter pod.
    wider = (SUPERVISOR[1] + 2) * POD_HEIGHT * 1e-6 * 0.25
    print(f"boards beside each other add {wider * 1e4:.1f} cm^2 of drag area, "
          f"against about {0.055 * 0.075 * 1e4:.0f} cm^2 for the whole aircraft")
    if len(sys.argv) > 1:
        draw(sys.argv[1], nose)


if __name__ == "__main__":
    main()
