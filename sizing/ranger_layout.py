#!/usr/bin/env python3
"""Where every part sits in the Ranger 600: the balance, and the drawings made from the same numbers.

    python3 sizing/ranger_layout.py                 the balance
    python3 sizing/ranger_layout.py layout.svg opening.svg   the drawings, one unit is 1 mm

x is in mm from the front edge of the wing at the body, positive towards the nose. Sizes of the body
were read from photos and most masses are assumed, see Design/ranger-layout.md.
"""
import random
import sys

CHORD = 86  # mm at the body, fitted to a photo
BALANCE = -26  # mm, where the aircraft as sold is assumed to balance: 30% of the chord
BATTERY = 56, 26, 8  # mm
BATTERY_G = 22
BATTERY_X = 33  # middle of the battery in the drawing: from 5 to 61 mm

# Name: mass in g, middle in mm. The aircraft as sold, 60 g by the specification.
SOLD_G = 60
SOLD = {
    "battery, 400 mAh": (10, 78),
    "circuit board with two servos": (6, 50),
    "aileron servo": (2, -18),
    "motor": (5, -110),
    "propeller": (1, -128),
    "wires": (1.5, 0),
}
# With our parts, without shell and battery.
OURS = {
    "front board": (1.8, 92),
    "airspeed tube and hose": (0.5, 100),
    "receiver": (3, 25),
    "wires": (2.5, 10),
    "aileron servo": (2, -18),
    "back board": (5, -28),
    "GPS antenna": (1, -30),
    "two tail servos": (3, -66),
    "motor controller": (2, -70),
    "motor": (5, -110),
    "propeller": (1, -128),
}


def total(parts):
  return sum(m for m, _ in parts.values()), sum(m * x for m, x in parts.values())


def shell(sold, balance):
  """The foam is what remains: its mass and moment follow from the aircraft as sold."""
  mass, moment = total(sold)
  return SOLD_G - mass, SOLD_G * balance - moment


def battery_place(sold, ours, balance, battery=BATTERY_G):
  """Where the middle of the battery must sit to keep the balance point of the aircraft as sold."""
  foam, foam_moment = shell(sold, balance)
  mass, moment = total(ours)
  return (balance * (foam + mass + battery) - foam_moment - moment) / battery


def balance_point(ours, battery_x, battery=BATTERY_G):
  foam, foam_moment = shell(SOLD, BALANCE)
  mass, moment = total(ours)
  return (foam_moment + moment + battery * battery_x) / (foam + mass + battery)


def spread(runs=20000):
  """Battery places when every assumed number varies: masses by 20%, places by 6 mm, balance by 5 mm."""
  rng = random.Random(1)

  def vary(parts):
    return {k: (m * rng.uniform(0.8, 1.2), x + rng.uniform(-6, 6)) for k, (m, x) in parts.items()}

  places = sorted(battery_place(vary(SOLD), vary(OURS), BALANCE + rng.uniform(-5, 5)) for _ in range(runs))
  return places[runs // 10], places[runs * 9 // 10]


def report():
  mass = shell(SOLD, BALANCE)[0] + total(OURS)[0] + BATTERY_G
  print(f"mass {mass:.1f} g, foam {shell(SOLD, BALANCE)[0]:.1f} g")
  print(f"battery middle for the same balance {battery_place(SOLD, OURS, BALANCE):.0f} mm, "
        "8 of 10 cases {:.0f} to {:.0f} mm".format(*spread()))
  print(f"as drawn, battery at {BATTERY_X}: balance {balance_point(OURS, BATTERY_X):.1f} mm")
  with_lead = balance_point(OURS | {"lead": (1, -370)}, BATTERY_X)
  earlier = OURS | {"two tail servos": (3, 36)}
  print(f"battery in front (68), tail servos in the old place: balance {balance_point(earlier, 68):.1f} mm")
  print(f"moving the battery 10 mm moves the balance {10 * BATTERY_G / mass:.1f} mm")
  print(f"1 g at the tail (-370) moves it {with_lead - balance_point(OURS, BATTERY_X):.1f} mm")
  heavier = OURS | {"motor": (8, -110)}
  print(f"motor of 8 g: battery at {battery_place(SOLD, heavier, BALANCE):.0f} mm")


# ---- drawings ----
FOAM, EDGE, HOLLOW, INK, SOFT = "#f3f3f0", "#8a8a86", "#ffffff", "#222", "#666"
COLOR = {
    "battery": "#f0b94d",
    "front": "#cfa3e0",
    "back": "#6fb583",
    "gps": "#5aa9d6",
    "receiver": "#8fb8e8",
    "servo": "#9aa0a6",
    "motor": "#e08a72",
    "cable": "#c9772b",
    "cut": "#c22"
}
# x, half the width outside and inside; from the photos, a few mm uncertain.
OUTSIDE = [(130, 1.5), (127, 7), (118, 11.5), (108, 14), (92, 16.5), (75, 18.5), (50, 19.5), (10, 19.5), (-30, 18.5),
           (-60, 16.5), (-90, 13), (-115, 10.5), (-150, 9.3)]
INSIDE = [(97, 9), (92, 10.5), (62, 12.5), (35, 13.5), (5, 13.3), (-52, 12.3), (-76, 10)]
# Side: x, height above the belly.
TOP = [(130, 23), (123, 29), (100, 34), (60, 34.6), (31, 34.5), (14, 49), (0, 49), (-30, 52), (-65, 61), (-95, 67),
       (-112, 66), (-118, 58), (-116, 44), (-112, 35), (-150, 27)]
BOTTOM = [(-150, 9), (-110, 4.5), (-70, 0.8), (-30, 0), (8, 0), (16, -3.5), (30, -4.5), (42, -2), (52, 1.5), (75, 3),
          (98, 5), (120, 13), (128, 19)]


class Page:
  """Nose to the left. ox is where x = 0 lies on the page, oy where across = 0 or height = 0 lies."""

  def __init__(self, width, height):
    self.width, self.height, self.out, self.ox, self.oy = width, height, [], 148.0, 0.0

  def p(self, x, y):
    return self.ox - x, self.oy - y

  def shape(self, points, fill, stroke=EDGE, width=0.35, extra="", close=True):
    d = "M" + " L".join("{:.2f},{:.2f}".format(*self.p(*q)) for q in points) + ("Z" if close else "")
    self.out.append(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{width}" '
                    f'stroke-linejoin="round" {extra}/>')

  def box(self, x0, x1, y0, y1, fill, label="", size=2.7, stroke="#333", extra=""):
    self.shape([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], fill, stroke, 0.3, extra)
    if label:
      self.text((x0 + x1) / 2, (y0 + y1) / 2 - size * 0.35, label, size, "middle")

  def line(self, points, color=INK, width=0.25, dash=""):
    self.shape(points, "none", color, width, f'stroke-dasharray="{dash}"' if dash else "", close=False)

  def text(self, x, y, words, size=2.9, anchor="start", color=INK, weight="normal"):
    a, b = self.p(x, y)
    self.raw(a, b, words, size, anchor, color, weight)

  def raw(self, a, b, words, size=2.9, anchor="start", color=INK, weight="normal"):
    for i, row in enumerate(words.split("\n")):
      self.out.append(f'<text x="{a:.2f}" y="{b + i * size * 1.25:.2f}" font-size="{size}" text-anchor="{anchor}" '
                      f'fill="{color}" font-weight="{weight}">{row}</text>')

  def label(self, target, at, words, anchor="middle", below=False):
    """A leader line from a part to its name: first row bold, the rest small."""
    head, *rest = words.split("\n")
    rows = 3.0 + 3.0 * len(rest)
    self.line([target, at], SOFT, 0.2)
    a, b = self.p(*target)
    self.out.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="0.6" fill="{INK}"/>')
    a, b = self.p(*at)
    b = b + 3.2 if below else b - rows + 2.2
    self.raw(a, b, head, 2.9, anchor, INK, "bold")
    if rest:
      self.raw(a, b + 3.1, "\n".join(rest), 2.4, anchor, "#444")

  def ruler(self, x0, x1):
    self.line([(x0, 0), (x1, 0)], INK, 0.25)
    for x in range(x1, x0 + 1, 5):
      self.line([(x, 0), (x, 2.4 if x % 10 == 0 else 1.3)], INK, 0.2)
      if x % 20 == 0:
        self.text(x, -3.3, f"{x}" if x <= 0 else f"+{x}", 2.6, "middle")

  def svg(self):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.width} {self.height}" width="{self.width}mm" '
            f'height="{self.height}mm" font-family="Helvetica, Arial, sans-serif">'
            f'<rect width="{self.width}" height="{self.height}" fill="#fff"/>' + "".join(self.out) + "</svg>\n")


def both(half):
  return half + [(x, -w) for x, w in reversed(half)]


def clipped(half, front):
  """The outline with the nose cut off at front."""
  behind = [q for q in half if q[0] < front]
  ahead = [q for q in half if q[0] >= front][-1]
  t = (front - behind[0][0]) / (ahead[0] - behind[0][0])
  return [(front, behind[0][1] + t * (ahead[1] - behind[0][1]))] + behind


NOSE_CUT = 107
B0, B1 = BATTERY_X - 28, BATTERY_X + 28


def top_view(g):
  for s in (1, -1):
    g.shape([(0, 0), (-1, s * 43), (-CHORD + 1.5, s * 43), (-CHORD, 0)], "#fafaf8")
    g.line([(-1, s * 43), (-CHORD + 1.5, s * 43)], "#fff", 0.8)
  g.shape(both(OUTSIDE), "none", EDGE, 0.25, 'stroke-dasharray="1.5 1"')
  g.shape(both(clipped(OUTSIDE, NOSE_CUT)), FOAM)
  g.shape(both(INSIDE), HOLLOW, "#bbb", 0.25)
  # The belly lid, seen through the body.
  g.box(-2, -80, -12.8, 12.8, "none", stroke=COLOR["cut"], extra='stroke-dasharray="2 1.2"')
  g.box(98, 5, -12.4, 12.4, "none", stroke="#555", extra='stroke-dasharray="0.6 1"')
  # Flat cable on the side of the battery, standing on its edge.
  g.line([(89, -3), (84, -7.5), (4, -7.5), (-5, -5)], COLOR["cable"], 0.9)
  g.box(B0, B1, -4, 4, COLOR["battery"], "Battery 56 × 26 × 8 mm, on its edge", 2.6)
  g.box(48, 60, 5, 13, "#e4e4df", stroke=EDGE)
  g.box(48, 60, -13, -9, "#e4e4df", stroke=EDGE)
  g.box(10, 40, 6.5, 11.5, COLOR["receiver"], "Receiver", 2.5)
  g.box(88, 91.5, -8.5, 8.5, "#b98acb")
  g.box(91.5, 92.5, -8.5, 8.5, COLOR["front"])
  g.box(92.5, 105, -4.2, 4.2, "#444")
  g.box(-5, -50, -11, 11, COLOR["back"])
  g.text(-27.5, 5, "Back board", 3.2, "middle")
  g.text(-27.5, -7.5, "45 × 22 mm", 2.7, "middle")
  for s in (1, -1):
    g.box(-58, -74, 0.7 * s, 8.7 * s, COLOR["servo"], "Servo", 2.3)
    g.line([(-73, 6 * s), (-110, 4 * s), (-150, 3 * s)], "#555", 0.35)
  g.box(-22, -40, 24, 42, COLOR["gps"])
  g.text(-32.5, 32, "GPS\nantenna", 2.8, "middle")
  g.line([(-31, 24), (-31, 11)], COLOR["gps"], 0.6)
  g.box(-62, -78, -3.5, 3.5, "none", stroke=COLOR["motor"], extra='stroke-dasharray="1 0.8"')
  g.box(-98, -122, -5, 5, COLOR["motor"], "Motor", 2.5)
  g.box(-126, -129, -32.5, 32.5, "#777", stroke="#555")
  # Wire from battery to the motor controller.
  g.line([(5, 1), (-3, 11.8), (-52, 11.8), (-62, 2)], "#c33", 0.5)


def balance_mark(g, y0, y1):
  x = balance_point(OURS, BATTERY_X)
  g.line([(x, y0), (x, y1)], "#1b4fd1", 0.5, "3 1.2")
  a, b = g.p(x, y0)
  g.out.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="2.1" fill="#fff" stroke="#1b4fd1" stroke-width="0.4"/>'
               f'<path d="M{a},{b} V{b - 2.1} A2.1,2.1 0 0 1 {a + 2.1},{b} Z '
               f'M{a},{b} V{b + 2.1} A2.1,2.1 0 0 1 {a - 2.1},{b} Z" '
               'fill="#1b4fd1"/>')


def side_view(g, wing_off=False, propeller_top=89.5):
  lift = 14 if wing_off else 0
  body = [q for q in BOTTOM if q[0] < NOSE_CUT]
  if wing_off:
    front = [(NOSE_CUT, 32.5), (100, 34), (60, 34.6), (31, 34.5), (17, 47), (6, 48.5), (1, 37), (-86, 34.5), (-112, 33),
             (-150, 27)]
    g.shape(front + body + [(NOSE_CUT, 7.8)], FOAM)
    g.shape([(x, y + lift) for x, y in [(5.5, 48.5), (0, 49), (-30, 52), (-65, 61), (-95, 67), (-112, 66), (
        -118, 58), (-116, 44), (-112, 36), (-86, 35), (1, 37.5)]], FOAM)
  else:
    g.shape([(NOSE_CUT, 32.5)] + [q for q in TOP if q[0] < NOSE_CUT] + body + [(NOSE_CUT, 7.8)], FOAM)
  g.shape([(97, 6), (97, 33.5), (31, 34.3), (15, 46), (5, 42), (5, 27), (-52, 27), (-76, 24), (-76, 4), (40, 4)],
          HOLLOW, "#bbb", 0.25)
  g.shape([(103, 33.5), (90, 37), (60, 41), (35, 45), (14, 49), (31, 34.5), (60, 34.6)], "#444", "#222", 0.3,
          'fill-opacity="0.75"')
  g.shape([(x, y + lift)
           for x, y in [(1, 38.5), (-3, 41.5), (-20, 44.5), (-45, 43), (-86, 36), (-20, 35.5), (-2, 36.8)]], "#e2e2dc")
  g.box(B0, B1, 5.5, 31.5, COLOR["battery"], "Battery", 3)
  g.box(10, 40, 7, 14, COLOR["receiver"], "Receiver", 2.5)
  g.box(88, 91.5, 6.5, 32, "#b98acb")
  g.box(91.5, 92.5, 6, 32, COLOR["front"])
  g.box(92.5, 105, 15, 23.4, "#444")
  g.box(-5, -50, 5, 13, COLOR["back"], "Back board", 3)
  g.box(-58, -74, 5, 21, COLOR["servo"], "Servo", 2.3)
  g.line([(-72, 20), (-110, 20), (-150, 20)], "#555", 0.35)
  g.box(-10, -26, 28 + lift, 36 + lift, COLOR["servo"])
  g.box(-62, -78, 45 + lift, 50 + lift, "#f0c0b0")
  g.box(-98, -122, 52 + lift, 62 + lift, COLOR["motor"], "Motor", 2.5)
  g.box(-126, -129, 24.5 + lift, propeller_top + lift, "#777", stroke="#555")
  g.box(-22, -40, 45.5 + lift, 47.5 + lift, COLOR["gps"])


def draw_layout():
  g = Page(297, 210)
  x = balance_point(OURS, BATTERY_X)
  g.raw(10, 11, "Ranger 600: where every part sits", 6, weight="bold")
  g.raw(10,
        17, "Scale 1:1 on A4. The body was read from photos and can be a few mm off. Nose to the left, distances in mm "
        "from the front "
        "edge of the wing.",
        3,
        color="#444")
  g.oy = 75
  g.raw(10, 27, "Top view", 4, weight="bold")
  top_view(g)
  balance_mark(g, 0, 44)
  g.text(x, 45.5, f"Balance point, {-x:.0f} mm behind the front edge (calculated)", 2.7, "middle", "#1b4fd1", "bold")
  g.label((103, 2), (116, 25), "Camera\ncut the nose off here,\nit would block the view", below=False)
  g.label((92, -6), (112, -25),
          "Front board 26 × 17 mm\nupright, with airspeed sensor and\ncompass, 31 mm from the battery",
          below=True)
  g.label((54, 9), (64, 27), "Foam tabs\nabout 10 mm between them:\nthe battery fits on its edge")
  g.label((70, -7.5), (58, -27), "Flat cable, 152 mm\nbeside the battery", below=True)
  g.label((22, 10.5), (24, 27), "Receiver\non the right wall")
  g.label((-73, -6), (-102, -27), "Two tail servos\nbehind the board,\nshortened steel wires", below=True)
  g.label((-77, 0), (-104, 24), "Motor controller\nin the hump, above")
  g.label((3, -10), (18, -27), "Hatch opening\ndotted line", below=True)
  g.label((-50, -12.8), (-46, -30), "Lid in the belly\n78 × 26 mm, red dashed line", below=True)
  g.oy = 122
  g.ruler(130, -120)
  g.oy = 190
  g.raw(10, 131.5, "Side view", 4, weight="bold")
  side_view(g, propeller_top=62)
  g.shape([(-2, 0), (-80, 1.6), (-80, 4.2), (-2, 3.6)], "#f6cfcf", COLOR["cut"], 0.4)
  balance_mark(g, 36, 62)
  g.label((-45, 1.6), (-40, -6),
          "Lid in the belly: board and tail servos come out here, the wing stays glued on",
          below=True)
  g.label((40, 40), (52, 52), "Hatch\nfor the battery")
  g.label((-18, 32), (12, 57), "Aileron servo\nstays")
  g.label((60, 6), (70, -6), "Flat cable along the side wall", below=True)
  g.raw(10,
        206, "Assumed: the balance point of the aircraft as sold and most masses. Not measured: wall thickness, "
        "the gap between the tabs, "
        "the space under the wing.",
        2.6,
        color="#444")
  # Check of the print.
  g.line([(-90 + 0, -11 + 0), (-140, -11)], INK, 0.4)
  g.text(-115, -14.5, "50 mm: check your print", 2.4, "middle")
  return g.svg()


def draw_opening():
  g = Page(297, 232)
  g.raw(10, 11, "Two ways to open the body without glue", 6, weight="bold")
  g.raw(10, 24, "A. Lid in the belly (advice)", 4.4, weight="bold")
  g.raw(10,
        29.5,
        "The wing stays glued on. No wires to unplug,\nthe wing cannot shift, nothing carries lift.",
        3,
        color="#444")
  g.oy = 104
  side_view(g)
  g.shape([(-2, -9), (-80, -7.4), (-80, -4.8), (-2, -5.4)], "#f6cfcf", COLOR["cut"], 0.4)
  g.line([(20, 1), (-130, 5.5)], "#222", 0.9)
  g.label((-6, -8), (14, -14), "Tape hinge in front\na landing pushes the lid shut", below=True)
  g.label((-76, -6.5), (-66, -14), "Two small magnets, or tape", below=True)
  g.label((18, 1), (72, -9),
          "Carbon strip 3 × 0.5 mm on both sides\nreplaces the stiffness of the cut foam",
          below=True)
  g.raw(10, 131, "B. Wing with rubber bands", 4.4, weight="bold")
  g.raw(10,
        136.5,
        "Wing, motor hump and aileron servo come off as one part.\nMotor and servo wires need plugs.",
        3,
        color="#444")
  g.oy = 218
  side_view(g, wing_off=True)
  for a in (9, -92):
    p, q = g.p(a, 31)
    g.out.append(f'<rect x="{p - 7}" y="{q - 6}" width="14" height="12" rx="1" fill="#d9b98a" '
                 f'stroke="#7a5a2a" stroke-width="0.3"/>'
                 f'<circle cx="{p}" cy="{q}" r="1.5" fill="#222"/>')
  g.line([(9, 31), (3, 53.5), (-20, 60), (-86, 52), (-92, 31)], "#2a8a3e", 0.9)
  g.label((9, 31), (40, 58), "Rod stub 3 mm\nin a plywood plate,\none on each side")
  g.label((-50, 57.3), (-48, 84), "Rubber bands left and right of the hump")
  g.label((-92, 29), (-104, 4), "Rear rod stubs", below=True)
  return g.svg()


if __name__ == "__main__":
  report()
  for path, draw in zip(sys.argv[1:], (draw_layout, draw_opening)):
    with open(path, "w", encoding="utf-8") as f:
      f.write(draw())
