"""Trains the network.

    python train.py DATA OUT [--fine] [--epochs 9] [--weights mobilenetv2_050.pt]

The start weights, trained on ImageNet, are mobilenetv2_050 of https://github.com/huggingface/pytorch-image-models.
"""
import argparse
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from scipy.ndimage import uniform_filter1d
from torch.nn import functional

from network import Network
from pictures import (CELL, CHECK, CLASSES, GROUND, OBSTACLE, SKY, TEST, TRUNK, bits, cells_from_points, dense_pictures,
                      read_frame, sequence_of)

HEIGHT, WIDTH = 256, 640  # camera pixels of one training picture
BATCH, DENSE = 16, 5      # pictures, of which this many have a label for every pixel
WEIGHT = torch.tensor([1.0, 1.0, 1.0, 3.0])  # trunks are rare
DENSE_TEST = 5  # every so many of the KITTI pictures with a full label are kept for testing


def prepare(data):
    """Reads everything once and keeps it as plain arrays, because reading the frames again costs more than training."""
    laser, dense = data / "laser.npz", data / "dense.npz"
    if not laser.exists():
        pictures, labels, names = [], [], []
        for path in sorted((data / "frames").glob("*.npz")):
            if sequence_of(path) == TEST:
                continue
            picture, points, hit = read_frame(path)
            # Every sequence has pictures of a slightly different size.
            small, label = np.zeros((272, 900), np.uint8), np.zeros((136, 450), np.uint8)
            cells = cells_from_points(points, hit, picture.shape)
            h, w = min(272, picture.shape[0]), min(900, picture.shape[1])
            small[:h, :w] = picture[:h, :w]
            label[:h // 2, :w // 2] = cells[:h // 2, :w // 2]
            pictures.append(small), labels.append(label), names.append(sequence_of(path))
        np.savez(laser, pictures=np.stack(pictures), labels=np.stack(labels), sequences=np.array(names))
    if not dense.exists():
        kept = {}
        for i, (source, name, picture, label) in enumerate(dense_pictures(data)):
            if source == "kitti" and int(name[:6]) % DENSE_TEST == 0:
                continue
            kept[f"p{i}"], kept[f"l{i}"] = picture, label
        np.savez(dense, **kept)
    a, b = np.load(laser), np.load(dense)
    pictures, labels, sequences = a["pictures"], a["labels"], a["sequences"]
    return pictures, labels, sequences, [(b[k], b["l" + k[1:]]) for k in b.files if k[0] == "p"]


def vary(picture, label, random):
    """A random part of the picture, at a random scale, mirrored or not, lighter or darker, sharp or blurred."""
    scale = np.exp(random.uniform(np.log(0.6), np.log(1.5)))
    h, w = min(picture.shape[0], round(HEIGHT / scale)), min(picture.shape[1], round(WIDTH / scale))
    top, left = 2 * random.integers(0, (picture.shape[0] - h) // 2 + 1), 2 * random.integers(0, (picture.shape[1] - w) // 2 + 1)
    part = Image.fromarray(picture[top:top + h, left:left + w])
    names = Image.fromarray(label[top // 2:(top + h) // 2, left // 2:(left + w) // 2])
    size = min(WIDTH, round(w * scale)), min(HEIGHT, round(h * scale))
    out, marks = np.zeros((HEIGHT, WIDTH), np.float32), np.zeros((HEIGHT // 2, WIDTH // 2), np.uint8)
    # Reducing without averaging would add noise that the real camera does not have.
    grey = np.asarray(part.resize(size, Image.BILINEAR), np.float32) / 255
    if random.random() < 0.3:
        grey = uniform_filter1d(grey, 3, axis=int(random.integers(2)))
    grey = np.clip(grey, 0, 1) ** np.exp(random.uniform(-0.5, 0.5)) * random.uniform(0.6, 1.3) + random.uniform(-0.1, 0.1)
    grey = grey + random.uniform(0, 0.03) * random.standard_normal(grey.shape, np.float32)
    out[:size[1], :size[0]] = np.clip(grey, 0, 1)
    marks[:size[1] // 2, :size[0] // 2] = np.asarray(names.resize((size[0] // 2, size[1] // 2), Image.NEAREST))
    if random.random() < 0.5:
        out, marks = out[:, ::-1], marks[:, ::-1]
    return out, marks


def cell_labels(marks):
    """One label for each cell of the answer. A trunk fills only part of a cell and still counts."""
    b, h, w = marks.shape
    blocks = marks.view(b, h // CELL, CELL, w // CELL, CELL).permute(0, 1, 3, 2, 4).flatten(3)
    known = (blocks > 0).sum(-1).clamp(min=1)
    out = torch.zeros(blocks.shape[:3], dtype=torch.uint8)
    for label, share in ((bits(SKY), 0.5), (bits(GROUND), 0.5), (bits(OBSTACLE, TRUNK), 0.4), (bits(OBSTACLE), 0.4), (bits(TRUNK), 0.2)):
        found = (blocks == label).sum(-1)
        out[(found > 0) & (found >= share * known)] = label
    return out


def loss_of(answer, labels):
    """How little the network believes in the classes that the label allows."""
    allowed = torch.stack([(labels >> c) & 1 for c in range(CLASSES)], 1).bool()
    belief = functional.log_softmax(answer, 1).masked_fill(~allowed, -1e4).logsumexp(1)
    weight = torch.zeros(labels.shape)
    for c in range(CLASSES):
        weight[labels == (1 << c)] = WEIGHT[c]
    weight[labels == bits(OBSTACLE, TRUNK)] = 1.0
    return -(belief * weight).sum() / weight.sum().clamp(min=1)


@torch.no_grad()
def check(network, pictures, labels):
    """Share of the cells marked as an obstacle, for each true class."""
    network.eval()
    marked, total = torch.zeros(CLASSES), torch.zeros(CLASSES)
    for start in range(0, len(pictures), 16):
        x = torch.from_numpy(pictures[start:start + 16, :HEIGHT, :WIDTH]).float()[:, None] / 255
        truth = cell_labels(torch.from_numpy(labels[start:start + 16, :HEIGHT // 2, :WIDTH // 2]))
        belief = network(x).softmax(1)
        obstacle = belief[:, OBSTACLE] + belief[:, TRUNK] > 0.5
        for c in range(CLASSES):
            here = truth == (1 << c)
            marked[c] += (obstacle & here).sum()
            total[c] += here.sum()
    network.train()
    return (marked / total.clamp(min=1)).tolist()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("data", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--fine", action="store_true")
    parser.add_argument("--epochs", type=int, default=9)
    parser.add_argument("--weights")
    a = parser.parse_args()
    torch.manual_seed(1)
    random = np.random.default_rng(1)
    pictures, labels, sequences, dense = prepare(a.data)
    learn, checks = np.flatnonzero(sequences != CHECK), np.flatnonzero(sequences == CHECK)
    network = Network(a.fine, a.weights).to(memory_format=torch.channels_last)  # a third faster
    steps = a.epochs * (len(learn) // (BATCH - DENSE))
    optimizer = torch.optim.AdamW(network.parameters(), 2e-3, weight_decay=1e-2)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 2e-3, steps, pct_start=0.1)
    started, total = time.time(), 0.0
    for step in range(1, steps + 1):
        batch = [vary(pictures[i], labels[i], random) for i in random.choice(learn, BATCH - DENSE)]
        batch += [vary(*dense[i], random) for i in random.integers(0, len(dense), DENSE)]
        x = torch.from_numpy(np.stack([p for p, _ in batch])).float()[:, None]
        loss = loss_of(network(x), cell_labels(torch.from_numpy(np.stack([m for _, m in batch]))))
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        total += loss.item()
        if step % 400 == 0 or step == steps:
            marks = check(network, pictures[checks], labels[checks])
            print(f"{step}/{steps} {time.time() - started:.0f} s, loss {total / (step % 400 or 400):.3f}, marked as obstacle: ground {marks[GROUND]:.3f} "
                  f"obstacle {marks[OBSTACLE]:.3f} trunk {marks[TRUNK]:.3f}", flush=True)
            total = 0.0
            torch.save({"fine": a.fine, "state": network.state_dict()}, a.out)


if __name__ == "__main__":
    main()
