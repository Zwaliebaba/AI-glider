#!/usr/bin/env python3
"""Parameter sets, plausible ranges and sample files for specialist F.

Usage: params.py [samples=300] [seed=20261225]

Writes for each airframe (a50 = 50 cm glider, es = EasyStar 3):
  samples_<a>.csv   row 0 nominal, rows 1..N independent uniform draws over [low, high]
  oat_<a>.csv       row 0 nominal, then for every sampled parameter one row at low and one at high
  world_<a>.csv     row 0 nominal, rows 1..N: airframe nominal, world and sensor constants drawn
The column order is fixed and is the one the C probes read (columns.h is generated here too).

Inertia: Izz is not drawn. It follows Ixx + Iyy in the nominal proportion, because a nearly flat
aircraft has Izz = Ixx + Iyy (both nominal sets obey that within 6%).
"""
import csv
import pathlib
import random
import sys

HERE = pathlib.Path(__file__).resolve().parent

# name, nominal 50 cm, (low, high) 50 cm, nominal EasyStar, (low, high) EasyStar
# A range of None means: not drawn (kept at the nominal value).
MODEL = [
    ("mass",                0.081,   (0.075, 0.088),     0.76,    (0.70, 0.85)),
    ("ixx",                 0.00038, (0.000266, 0.000494), 0.032, (0.0224, 0.0416)),
    ("iyy",                 0.00031, (0.000217, 0.000403), 0.037, (0.0259, 0.0481)),
    ("izz",                 0.00067, None,               0.065,   None),
    ("span",                0.50,    (0.495, 0.505),     1.366,   (1.359, 1.373)),
    ("chord",               0.11,    (0.1067, 0.1133),   0.205,   (0.199, 0.211)),
    ("inner_dihedral_deg",  4.0,     (2.5, 5.5),         4.0,     (2.0, 6.0)),
    ("outer_dihedral_deg",  16.0,    (12.0, 20.0),       8.0,     (5.0, 11.0)),
    ("wing_incidence_deg",  2.0,     (1.0, 3.0),         2.0,     (1.0, 3.0)),
    ("wing_ahead_of_cg",    0.006,   (0.001, 0.011),     0.020,   (0.010, 0.030)),
    ("max_lift",            0.95,    (0.80, 1.15),       1.0,     (0.90, 1.25)),
    ("wing_profile_drag",   0.028,   (0.022, 0.035),     0.028,   (0.022, 0.035)),
    ("body_drag_area",      0.00088, (0.00066, 0.00110), 0.00504, (0.0035, 0.0076)),
    ("aileron_effectiveness", 0.0,   None,               0.35,    (0.25, 0.50)),
    ("tail_arm",            0.25,    (0.2425, 0.2575),   0.55,    (0.5335, 0.5665)),
    ("htail_area",          0.0125,  (0.0121, 0.0129),   0.045,   (0.038, 0.052)),
    ("vtail_area",          0.0044,  (0.00427, 0.00453), 0.020,   (0.017, 0.023)),
    ("tail_incidence_deg",  1.4,     (0.4, 2.4),         1.4,     (0.4, 2.4)),
    ("control_effectiveness", 0.55,  (0.40, 0.70),       0.55,    (0.40, 0.70)),
    ("max_deflection_deg",  25.0,    (20.0, 30.0),       25.0,    (12.0, 28.0)),
    ("static_thrust",       0.75,    (0.60, 0.90),       8.0,     (5.5, 9.0)),
    ("zero_thrust_speed",   13.0,    (10.0, 16.0),       22.0,    (17.0, 27.0)),
    ("propeller_diameter",  0.10,    None,               0.178,   None),
    ("drive_efficiency",    0.48,    (0.35, 0.60),       0.60,    (0.45, 0.70)),
    ("avionics_power",      1.35,    (1.0, 2.0),         1.35,    (1.0, 2.5)),
    # constants hard-coded in aircraft.c (same value for both airframes)
    ("wing_zero_lift_deg",  -4.0,    (-5.5, -2.5),       -4.0,    (-5.5, -2.5)),
    ("oswald",              0.85,    (0.70, 0.95),       0.85,    (0.70, 0.95)),
    ("wing_cm",             -0.08,   (-0.11, -0.04),     -0.08,   (-0.11, -0.04)),
    ("wing_slope_factor",   1.0,     (0.85, 1.05),       1.0,     (0.85, 1.05)),
    ("htail_slope_factor",  1.0,     (0.75, 1.10),       1.0,     (0.75, 1.10)),
    ("vtail_slope_factor",  1.0,     (0.75, 1.25),       1.0,     (0.75, 1.25)),
    ("downwash_factor",     1.0,     (0.60, 1.20),       1.0,     (0.60, 1.20)),
    ("tail_max_lift",       0.8,     (0.60, 0.95),       0.8,     (0.60, 0.95)),
    ("tail_cd0",            0.025,   (0.018, 0.040),     0.025,   (0.018, 0.040)),
    ("re_exponent",         0.5,     (0.3, 0.7),         0.5,     (0.3, 0.7)),
    ("stall_blend_deg",     3.0,     (2.0, 8.0),         3.0,     (2.0, 8.0)),
    ("plate_gain",          1.1,     (1.0, 1.6),         1.1,     (1.0, 1.6)),
    # flight.cpp
    ("battery_wh",          3.7,     (3.3, 4.2),         24.4,    (22.0, 25.5)),
]

# Constants of flight.cpp and sensors.cpp; the same for both airframes.
WORLD = [
    ("servo_lag",        0.04, (0.02, 0.10)),
    ("launch_speed",     7.5,  (5.5, 9.0)),
    ("gust_scale",       1.0,  (0.5, 1.75)),
    ("gust_tau",         2.0,  (1.0, 6.0)),
    ("imu_noise_scale",  1.0,  (0.5, 4.0)),
    ("imu_offset_scale", 1.0,  (0.5, 3.0)),
    ("gnss_delay_ms",    120,  (60, 300)),
    ("gnss_scale",       1.0,  (0.5, 2.5)),
    ("baro_scale",       1.0,  (0.5, 3.0)),
    ("airspeed_scale",   1.0,  (0.5, 3.0)),
    ("compass_scale",    1.0,  (0.5, 5.0)),
]

NAMES = [m[0] for m in MODEL] + [w[0] for w in WORLD]


def nominal(airframe: str) -> list[float]:
    k = 1 if airframe == "a50" else 3
    return [m[k] for m in MODEL] + [w[1] for w in WORLD]


def ranges(airframe: str) -> list:
    k = 2 if airframe == "a50" else 4
    return [m[k] for m in MODEL] + [None] * len(WORLD)


def fix_izz(row: list[float], base: list[float]) -> None:
    i = {n: j for j, n in enumerate(NAMES)}
    row[i["izz"]] = base[i["izz"]] * (row[i["ixx"]] + row[i["iyy"]]) / (base[i["ixx"]] + base[i["iyy"]])


def write(path: pathlib.Path, rows: list[list[float]], labels: list[str]) -> None:
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["label"] + NAMES)
        for label, row in zip(labels, rows):
            w.writerow([label] + [f"{v:.10g}" for v in row])


def main() -> None:
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 20261225
    for airframe in ("a50", "es"):
        base, rng = nominal(airframe), ranges(airframe)
        random.seed(f"{seed}-{airframe}-model")
        rows, labels = [list(base)], ["nominal"]
        for n in range(1, count + 1):
            row = [random.uniform(*r) if r else b for b, r in zip(base, rng)]
            fix_izz(row, base)
            rows.append(row)
            labels.append(f"mc{n}")
        write(HERE / f"samples_{airframe}.csv", rows, labels)

        rows, labels = [list(base)], ["nominal"]
        for j, r in enumerate(rng):
            if not r:
                continue
            for end, value in (("lo", r[0]), ("hi", r[1])):
                row = list(base)
                row[j] = value
                fix_izz(row, base)
                rows.append(row)
                labels.append(f"{NAMES[j]}:{end}")
        write(HERE / f"oat_{airframe}.csv", rows, labels)

        random.seed(f"{seed}-world")  # the same world draws for both airframes
        rows, labels = [list(base)], ["nominal"]
        first = len(MODEL)
        for n in range(1, count + 1):
            row = list(base)
            for j, w in enumerate(WORLD):
                value = random.uniform(*w[2])
                row[first + j] = round(value) if w[0] == "gnss_delay_ms" else value
            rows.append(row)
            labels.append(f"w{n}")
        write(HERE / f"world_{airframe}.csv", rows, labels)

    with (HERE / "columns.h").open("w") as f:
        f.write("// Generated by params.py: column order of the sample files.\n")
        f.write("enum {\n" + "".join(f"    COL_{n.upper()},\n" for n in NAMES) + "    COL_COUNT\n};\n")
        f.write(f"enum {{ COL_FIRST_WORLD = COL_{WORLD[0][0].upper()} }};\n")
    print(f"wrote {count} samples per airframe, seed {seed}, {len(NAMES)} columns")


if __name__ == "__main__":
    main()
