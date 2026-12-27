"""Measures from how far the network recognises trunks, posts and trees.

    python measure.py DATA NETWORK [--sequence 8] [--every 5] [--level 0.7] [--table trunks.csv]

Trunks and posts: the laser gives their distance and width. One counts as recognised when the network marks at least
half of the cells on its lowest 0.8 m, because the glider works out the distance from the foot. In front of a hedge or
a car the network marks that spot anyway. So the other tables take only trunks and posts with nothing but ground beside
their foot. "bare ground" is how often it marks the ground 5 to 9 cells beside them: if that is as much as the trunk, it
has recognised nothing. From a car most of these trunks are close by. To imitate more distance, the last table also uses
pictures made smaller, and counts by the width in the picture.

Trees with their leaves: the laser does not reach treetops. So this uses pictures with a label for every pixel, and
makes them smaller too.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
import onnxruntime
import torch
from PIL import Image
from scipy import ndimage
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from kitti import FOCAL
from network import Network
from pictures import GROUND, LASER, OBSTACLE, POST_LABEL, SKY, TRUNK, TRUNK_LABEL, bits, dense_pictures, read_frame
from train import DENSE_TEST

NEAR = FOCAL / 2   # pixels of the network at 1 m for 1 m
CELL = 8           # camera pixels per cell of the answer
NEARBY = 20        # m, up to here the pictures are made smaller
LOW = 0.8          # m, the part of a trunk that has to be recognised
DISTANCES = (5, 10, 20, 30, 40, 50, 60, 80)
WIDTHS = (0.3, 0.7, 1, 1.5, 2, 3, 4, 6, 10, 20)
SMALLER = (1, 1.5, 2, 3, 4, 6, 8)


class Rounded:
    """A network rounded to 8 bits by export.py."""

    def __init__(self, path):
        self.session = onnxruntime.InferenceSession(str(path))

    def __call__(self, picture):
        return torch.from_numpy(self.session.run(None, {"picture": picture.numpy()})[0])


def load(path):
    if path.suffix == ".onnx":
        return Rounded(path)
    kept = torch.load(path, weights_only=True)
    network = Network(kept["fine"])
    network.load_state_dict(kept["state"])
    return network.eval()


@torch.no_grad()
def believe(network, picture):
    """For every cell, how strongly the network believes in an obstacle."""
    h, w = picture.shape
    whole = np.pad(picture, ((0, -h % 64), (0, -w % 64)))  # black, as around the pictures it learned from
    belief = network(torch.from_numpy(whole).float()[None, None] / 255).softmax(1)[0]
    return (belief[OBSTACLE] + belief[TRUNK]).numpy()[:(h + CELL - 1) // CELL, :(w + CELL - 1) // CELL]


def upright_things(points, names, label):
    """Separates the trunks, or posts, of one picture. Yields the laser points of each."""
    own = points[names == label]
    if len(own) < 6:
        return
    pairs = cKDTree(own[:, [2, 4]]).sparse_distance_matrix(cKDTree(own[:, [2, 4]]), 0.4)
    count, group = connected_components(pairs, directed=False)
    for i in range(count):
        part = own[group == i]
        if len(part) >= 6 and np.ptp(part[:, 3]) > 0.8:
            yield part


def same_place(places, place):
    """The number of the trunk that stands here, so that one trunk in many pictures counts once."""
    for number, other in enumerate(places):
        if np.hypot(*(other - place)) < 1:
            return number
    places.append(place)
    return len(places) - 1


def share_marked(marked, points):
    if marked is None:
        return 0.0
    cells = np.unique((points[:, :2] / CELL).astype(int), axis=0)
    return marked[cells[:, 0], cells[:, 1]].mean()


def width_of(low):
    """Pixels of the network. Laser points lie 0.4 pixels apart."""
    rows = np.round(low[:, 0] / 3)
    return np.median([np.ptp(low[rows == r, 1]) for r in np.unique(rows)]) / 2 + 0.4


def judge(part, points, names, marked, smaller=1):
    """What the laser says about one trunk, and what the network makes of it in a picture that is this much smaller."""
    low = part[part[:, 3] > part[:, 3].max() - LOW]
    if len(low) < 4:
        return None
    low, row, column = low.copy(), points[:, 0] / smaller, points[:, 1] / smaller
    width, distance = width_of(low), float(np.median(np.hypot(part[:, 2], part[:, 4])))
    low[:, :2] /= smaller
    left, right = low[:, 1].min(), low[:, 1].max()
    level = (row >= low[:, 0].min() - 1) & (row <= low[:, 0].max() + 1) & (LASER[names] > 0)
    free, strips = True, {}
    for name, near, far in (("beside", 1, 3), ("ground", 5, 9)):
        strips[name] = []
        for start, end in ((left - far * CELL, left - near * CELL), (right + near * CELL, right + far * CELL)):
            here = level & (column > start) & (column < end)
            ground = LASER[names[here]] == bits(GROUND)
            if ground.sum() >= 2 and ground.all():
                strips[name].append(np.column_stack([row[here], column[here]]))
        free &= name != "beside" or len(strips[name]) == 2
    share = {k: share_marked(marked, np.concatenate(v)) if v else "" for k, v in strips.items()}
    return {"distance": distance * smaller, "width_m": width * distance / NEAR, "pixels": width / smaller, "smaller": smaller,
            "free": int(free), "low": share_marked(marked, low), **share}


def false_alarms(marked, points, names, shape):
    """Cells with only ground in and around them, up to 40 m away, and how many of them are marked."""
    near = np.hypot(points[:, 2], points[:, 4]) < 40
    known, other = np.zeros(shape, bool), np.zeros(shape, bool)
    cell = (points[:, :2] / CELL).astype(int)
    ground = LASER[names] == bits(GROUND)
    known[cell[ground & near, 0], cell[ground & near, 1]] = True
    other[cell[~ground, 0], cell[~ground, 1]] = True
    clear = known & ~ndimage.binary_dilation(other, np.ones((3, 3)))
    return int((marked & clear).sum()), int(clear.sum())


def tree_rows(network, data, level):
    """Trees of the fully labelled pictures that were kept apart, at several sizes: width in pixels and share marked."""
    tree = bits(OBSTACLE, TRUNK)
    for source, name, picture, label in dense_pictures(data):
        if source != "kitti" or int(name[:6]) % DENSE_TEST:
            continue
        for smaller in (1, 2, 3, 4, 6, 8):
            size = picture.shape[1] // smaller, picture.shape[0] // smaller
            small = np.asarray(Image.fromarray(picture).resize(size, Image.BOX))
            marks = np.asarray(Image.fromarray(label).resize((size[0] // 2, size[1] // 2), Image.NEAREST))
            marked = believe(network, small) > level
            things, count = ndimage.label(marks == tree)
            for number, box in enumerate(ndimage.find_objects(things), 1):
                own = things[box] == number
                width = int(own.sum(1).max())
                if own.sum() < 6 or own.shape[0] < 0.7 * width:  # hedges are no trees
                    continue
                r, c = np.nonzero(own)
                r, c = r + box[0].start, c + box[1].start
                around = ndimage.binary_dilation(things == number, iterations=2) & (things != number)
                free = np.isin(marks[around], (bits(SKY), bits(GROUND))).mean()
                yield {"pixels": width, "smaller": smaller, "sky": free, "marked": marked[r // 4, c // 4].mean()}


def half_point(x, good):
    """The x at which half are recognised, from a logistic curve through all of them."""
    x, good = np.log(np.asarray(x, float)), np.asarray(good, float)
    a = np.column_stack([np.ones_like(x), x - x.mean()])
    w = np.zeros(2)
    for _ in range(50):
        p = 1 / (1 + np.exp(-a @ w))
        w += np.linalg.solve(a.T @ (a * (p * (1 - p))[:, None]) + 1e-3 * np.eye(2), a.T @ (good - p) - 1e-3 * w)
    return float(np.exp(x.mean() - w[0] / w[1])), float(w[1])


def recognised(row):
    return row["low"] >= 0.5


def table(rows, key, borders, unit):
    for near, far in zip(borders, borders[1:]):
        here = [r for r in rows if near <= r[key] < far]
        if len(here) >= 10:
            bare = [r["ground"] >= 0.5 for r in here if r["ground"] != ""]
            print(f"  {near}-{far} {unit}".ljust(14) + f"{len(here):5d} of {len({r['thing'] for r in here}):4d}  "
                  f"recognised {100 * np.mean([recognised(r) for r in here]):3.0f}%"
                  + (f"  bare ground {100 * np.mean(bare):3.0f}%" if len(bare) >= 10 else ""))


def report(kind, rows):
    print(f"\n{kind}: {len(rows)}, median width {100 * np.median([r['width_m'] for r in rows]):.0f} cm")
    print(" with anything beside them, by distance")
    table([r for r in rows if r["smaller"] == 1], "distance", DISTANCES, "m")
    free = [r for r in rows if r["free"]]
    print(" with only ground beside them, by distance")
    table([r for r in free if r["smaller"] == 1], "distance", DISTANCES, "m")
    print(" with only ground beside them, by width in the picture, not made smaller")
    table([r for r in free if r["smaller"] == 1], "pixels", WIDTHS, "px")
    print(" with only ground beside them, by width in the picture")
    table(free, "pixels", WIDTHS, "px")
    if len({recognised(r) for r in free}) == 2:
        half, slope = half_point([r["pixels"] for r in free], [recognised(r) for r in free])
        print(f"  half of them at {half:.1f} pixels (steepness {slope:.1f}): 30 cm wide at {0.3 * NEAR / half:.0f} m")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("data", type=Path)
    parser.add_argument("network", type=Path)
    parser.add_argument("--sequence", type=int, default=8)
    parser.add_argument("--every", type=int, default=5, help="of the pictures, except for those made smaller")
    parser.add_argument("--level", type=float, default=0.7, help="belief from which a cell counts as an obstacle")
    parser.add_argument("--table", type=Path)
    a = parser.parse_args()
    network = load(a.network)
    poses = np.loadtxt(a.data / f"labels/dataset/sequences/{a.sequence:02}/poses.txt").reshape(-1, 3, 4)
    places, found = [], {"trunks": [], "posts": []}
    wrong = clear = alarmed = frames = 0
    for path in sorted((a.data / "frames").glob(f"{a.sequence:02}_*.npz")):
        picture, points, names = read_frame(path)
        # Without the lowest rows and the right edge it needs no black border.
        picture = picture[:256, :896]
        inside = (points[:, 0] < 256) & (points[:, 1] < 896)
        points, names = points[inside], names[inside]
        number = int(path.stem[3:])
        sizes = {}
        for smaller in SMALLER:
            size = round(picture.shape[1] / smaller), round(picture.shape[0] / smaller)
            sizes[smaller] = np.asarray(Image.fromarray(picture).resize(size, Image.BOX))
        marked = {}
        for kind, label in (("trunks", TRUNK_LABEL), ("posts", POST_LABEL)):
            for part in upright_things(points, names, label):
                near = np.hypot(part[:, 2], part[:, 4]).mean() < NEARBY
                for smaller in SMALLER if near else (1,):
                    if smaller == 1 and number % a.every and not near:
                        continue
                    row = judge(part, points, names, None, smaller)
                    if not row or (not row["free"] and (smaller > 1 or number % a.every)):
                        continue
                    if smaller not in marked:
                        marked[smaller] = believe(network, sizes[smaller]) > a.level
                    row = judge(part, points, names, marked[smaller], smaller)
                    place = poses[number] @ np.append(part[:, 2:5].mean(0), 1)
                    found[kind].append({"picture": path.stem, "thing": same_place(places, place[[0, 2]]), **row})
        if number % a.every == 0:
            if 1 not in marked:
                marked[1] = believe(network, picture) > a.level
            bad, all_ = false_alarms(marked[1], points, names, marked[1].shape)
            wrong, clear, alarmed, frames = wrong + bad, clear + all_, alarmed + (bad > 0), frames + 1
    print(f"{a.network} at level {a.level}, sequence {a.sequence}, {frames} pictures")
    print(f"false alarms: {100 * wrong / clear:.2f}% of the clear cells within 40 m, in {100 * alarmed / frames:.0f}% of the pictures")
    for kind, rows in found.items():
        report(kind, rows)
    trees = list(tree_rows(network, a.data, a.level))
    print("\ntrees with leaves, by width in the picture")
    for near, far in ((2, 4), (4, 6), (6, 10), (10, 15), (15, 25), (25, 50), (50, 200)):
        for title, part in (("all", trees), ("free", [t for t in trees if t["sky"] > 0.5])):
            here = [t["marked"] >= 0.5 for t in part if near <= t["pixels"] < far]
            if len(here) >= 8:
                print(f"  {near}-{far} px, {title}: {len(here)}, recognised {100 * np.mean(here):.0f}%")
    if a.table:
        with open(a.table, "w", newline="") as file:
            rows = [{"kind": k, **r} for k in found for r in found[k]]
            writer = csv.DictWriter(file, rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
