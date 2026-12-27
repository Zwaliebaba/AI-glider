"""Reads the training pictures and their labels.

DATA holds:
    frames/      from kitti.py
    labels/      https://semantic-kitti.org/assets/data_odometry_labels.zip, unpacked: what every laser point has hit
    semantics/   https://s3.eu-central-1.amazonaws.com/avg-kitti/data_semantics.zip, unpacked: 200 fully labelled pictures
    camvid/      https://s3.amazonaws.com/fast-ai-imagelocal/camvid.tgz, unpacked: 701 fully labelled pictures

The laser scanner looks at most 2 degrees up, so sky and treetops come only from the last two.

A label is a set of classes, one bit each, because some sources do not say which one it is: they call a trunk "tree".
"""
from pathlib import Path

import numpy as np
from PIL import Image

SKY, GROUND, OBSTACLE, TRUNK = range(4)  # TRUNK is also an obstacle: bare trunks, posts and masts
CLASSES = 4
CELL = 4  # pixels of the network per cell of its answer
TEST = 8  # the sequence that others test on too; the network never learns from it
CHECK = 10  # the sequence for choices during training

TRUNK_LABEL, POST_LABEL = 71, 80  # of the laser points
GROUND_LABELS = (40, 44, 48, 49, 60, 72)
NOTHING_LABELS = (0, 1)  # not labelled, or a wrong measurement


def bits(*classes):
    return sum(1 << c for c in classes)


def _table(size, other, groups):
    table = np.full(size, other, np.uint8)
    for names, value in groups:
        table[list(names)] = value
    return table


LASER = _table(260, bits(OBSTACLE), ((NOTHING_LABELS, 0), (GROUND_LABELS, bits(GROUND)), ((TRUNK_LABEL, POST_LABEL), bits(TRUNK))))
# The numbers of Cityscapes: ground, void, posts, trees, sky.
KITTI = _table(256, bits(OBSTACLE), ((range(7), 0), ((6, 7, 8, 9, 10, 22), bits(GROUND)), ((17, 18), bits(TRUNK)),
                                     ((21,), bits(OBSTACLE, TRUNK)), ((23,), bits(SKY)), ((255,), 0)))
# The order of camvid/codes.txt.
CAMVID = _table(256, bits(OBSTACLE), (((30, 11), 0), ((10, 11, 15, 17, 18, 19), bits(GROUND)), ((8,), bits(TRUNK)),
                                      ((26,), bits(OBSTACLE, TRUNK)), ((21,), bits(SKY))))


def sequence_of(path):
    return int(path.name[:2])


def hidden(points):
    """Laser points that the camera cannot see: the scanner stands elsewhere and looks past the edge of something nearer."""
    row, column = (points[:, 0] / 2).astype(int), (points[:, 1] / 2).astype(int)
    nearest = np.full((row.max() + 5, column.max() + 3), np.inf, np.float32)
    np.minimum.at(nearest, (row + 2, column + 1), points[:, 4])
    around = nearest[2:-2, 1:-1].copy()
    for down in range(-2, 3):
        for right in (-1, 0, 1):
            around = np.minimum(around, nearest[2 + down:nearest.shape[0] - 2 + down, 1 + right:nearest.shape[1] - 1 + right])
    return points[:, 4] > 1.1 * around[row, column] + 0.5


def read_frame(path):
    """Picture, points (row, column, and right, down, ahead in m) and what each point has hit."""
    with np.load(path) as file:
        picture, points, index = file["picture"], file["points"], file["index"]
    label = path.parent.parent / f"labels/dataset/sequences/{path.name[:2]}/labels/{path.name[3:9]}.label"
    names = (np.fromfile(label, np.uint32) & 0xFFFF)[index]
    seen = ~hidden(points)
    return picture, points[seen], names[seen]


def cells_from_points(points, names, shape):
    """The label of every pair of camera pixels, as wide as one pixel of the network. 0 where no laser point fell."""
    row, column = (points[:, 0] / 2).astype(int), (points[:, 1] / 2).astype(int)
    out = np.zeros(((shape[0] + 1) // 2, (shape[1] + 1) // 2), np.uint8)
    label = LASER[names]
    for value in (bits(GROUND), bits(OBSTACLE), bits(TRUNK)):  # an obstacle wins
        out[row[label == value], column[label == value]] = value
    return out


def dense_pictures(data):
    """Pairs of picture and label with a label for every pixel, both at the scale of the camera."""
    for path in sorted((data / "semantics/training/image_2").glob("*.png")):
        picture, label = Image.open(path).convert("L"), Image.open(path.parents[1] / "semantic" / path.name)
        yield "kitti", path.name, *_scaled(picture, KITTI[np.asarray(label)], 522.2 / 721.5)
    for path in sorted((data / "camvid/images").glob("*.png")):
        picture, label = Image.open(path).convert("L"), Image.open(path.parents[1] / "labels" / f"{path.stem}_P.png")
        yield "camvid", path.name, *_scaled(picture, CAMVID[np.asarray(label)], 0.72)


def _scaled(picture, label, scale):
    size = round(picture.width * scale), round(picture.height * scale)
    half = (size[0] + 1) // 2, (size[1] + 1) // 2
    return np.asarray(picture.resize(size, Image.BOX)), np.asarray(Image.fromarray(label).resize(half, Image.NEAREST))
