#!/usr/bin/env python3
"""How far ahead the glider must see an obstacle to turn away from it, and what the camera shows there.

    python3 sizing/obstacle.py

The turn goes through 90 degrees, enough for a row of trees. The speeds are estimates from sizing.py.
"""
from math import asin, atan, cos, degrees, pi, radians, sqrt, tan

G = 9.81
SEE = 0.4            # s: several frames that agree, and passing on the request
MARGIN = 5.0         # m left between wing and obstacle
FIELD_OF_VIEW = 63   # degrees across the width of the picture, not its diagonal
SENSOR, NETWORK = 604, 320   # pixels across a square image, as taken and as given to the network


def distance(speed, roll_in, bank, tailwind):
    """Turn radius and the distance to the obstacle at which it must be recognised, m."""
    radius = speed**2 / (G * tan(radians(bank)))
    turn = pi / 2 * radius / speed
    return radius, (SEE + roll_in) * (speed + tailwind) + radius + turn * tailwind + MARGIN


def pixels(size, range_m, across):
    return across / 2 / tan(radians(FIELD_OF_VIEW / 2)) * size / range_m


def main():
    for name, speed, roll_in in (("Ranger 600", 6.4, 0.9), ("EasyStar 3", 8.4, 1.0)):
        for bank in (30, 45):
            for wind in (0, 3):
                radius, needed = distance(speed, roll_in, bank, wind)
                print(f"{name}  {bank} deg bank, {wind} m/s behind: radius {radius:4.1f} m, see it at "
                      f"{needed:4.1f} m, stall speed x {1 / sqrt(cos(radians(bank))):.2f}")
    square = 2 * degrees(atan(604 / 644 * tan(radians(FIELD_OF_VIEW / 2))))   # a square cut from 644 x 604 pixels
    print(f"\nview to each side: {FIELD_OF_VIEW / 2:.1f} deg, or {square / 2:.0f} deg after cutting the picture square")
    for name, speed in (("Ranger 600", 6.4), ("EasyStar 3", 8.4)):
        print(f"{name}: 3 m/s from the side moves the flight path {degrees(asin(3 / speed)):.0f} deg away from the nose")
    print("\npixels across at 30 m      network   sensor")
    for what, size in (("tree, 8 m", 8), ("trunk, 30 cm", 0.3), ("branch, 5 cm", 0.05), ("power line, 2 cm", 0.02)):
        print(f"{what:<25}{pixels(size, 30, NETWORK):>8.1f}{pixels(size, 30, SENSOR):>9.1f}")
    print("\ntwo cameras, distance error at 30 m for a quarter pixel, and for a 0.1 degree twist of the wing")
    focal = pixels(1, 1, SENSOR)
    for base in (0.03, 0.4):
        print(f"{100 * base:4.0f} cm apart: {900 * 0.25 / (focal * base):5.1f} m {900 * radians(0.1) / base:5.1f} m")


if __name__ == "__main__":
    main()
