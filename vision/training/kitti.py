"""Fetches the part of KITTI that we need, without downloading its 200 GB.

    python kitti.py DATA 5        every fifth picture of all sequences, for training
    python kitti.py DATA 1 8      every picture of the test sequence, for measuring

KITTI has grey pictures from a car with a laser scanner next to the camera, so every labelled laser point has a
distance. For every n-th picture of the sequences with labels this keeps the picture, scaled so that one pixel covers
as much as one pixel of our own camera, and the laser points that fall inside it.

The licence, CC BY-NC-SA 3.0, allows no commercial use.
"""
import io
import sys
import threading
import zipfile
from concurrent.futures import ThreadPoolExecutor
from math import radians, tan
from pathlib import Path

import numpy as np
import requests
from PIL import Image

SERVER = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
FOCAL = 640 / 2 / tan(radians(63 / 2))  # pixels, of our camera; the network gets half of that
SEQUENCES = range(11)                   # the ones with labels
_local = threading.local()


class RemoteFile(io.RawIOBase):
    """A file on the server, of which only the parts that are read get downloaded."""

    def __init__(self, url):
        self.url, self.at = url, 0
        self.size = int(requests.head(url, timeout=30).headers["Content-Length"])

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.at

    def seek(self, offset, whence=0):
        self.at = offset + (0, self.at, self.size)[whence]
        return self.at

    def read(self, count=-1):
        end = self.size if count < 0 else min(self.size, self.at + count)
        if end <= self.at:
            return b""
        data = fetch(self.url, self.at, end)
        self.at = end
        return data


def fetch(url, start, end):
    if not hasattr(_local, "session"):
        _local.session = requests.Session()
    for attempt in range(5):
        try:
            answer = _local.session.get(url, headers={"Range": f"bytes={start}-{end - 1}"}, timeout=60)
            answer.raise_for_status()
            return answer.content
        except requests.RequestException:
            if attempt == 4:
                raise


class RemoteZip:
    def __init__(self, name):
        self.url = SERVER + name
        self.entries = {i.filename: i for i in zipfile.ZipFile(RemoteFile(self.url)).infolist()}

    def read(self, name):
        entry = self.entries[name]
        # The header of the file itself has a variable length, so read a little more than needed.
        data = fetch(self.url, entry.header_offset, entry.header_offset + entry.compress_size + 1024)
        start = 30 + int.from_bytes(data[26:28], "little") + int.from_bytes(data[28:30], "little")
        body = data[start:start + entry.compress_size]
        return zipfile.zlib.decompress(body, -15) if entry.compress_type else body


def read_calibration(text):
    """Projection of the left grey camera, and the position of the laser scanner relative to it."""
    rows = {line.split(":")[0]: np.array(line.split()[1:], float).reshape(3, 4) for line in text.splitlines() if ":" in line}
    return rows["P0"], rows["Tr"]


def shrink(picture, points, projection, mounting):
    """The picture at the scale of our camera, and the laser points in it: row, column, camera axes, number in the scan."""
    scale = FOCAL / projection[0, 0]
    width, height = round(picture.width * scale), round(picture.height * scale)
    camera = points[:, :3] @ mounting[:, :3].T + mounting[:, 3]
    front = np.flatnonzero(camera[:, 2] > 2)
    at = camera[front] @ projection[:, :3].T
    column, row = at[:, 0] / at[:, 2] * width / picture.width, at[:, 1] / at[:, 2] * height / picture.height
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    front = front[inside]
    small = np.asarray(picture.resize((width, height), Image.BOX))
    return small, np.column_stack([row[inside], column[inside], camera[front]]).astype(np.float32), front.astype(np.int32)


def main():
    out, every = Path(sys.argv[1]) / "frames", int(sys.argv[2])
    sequences = [int(n) for n in sys.argv[3:]] or SEQUENCES
    out.mkdir(parents=True, exist_ok=True)
    pictures, scans, calibration = (RemoteZip(f"data_odometry_{part}.zip") for part in ("gray", "velodyne", "calib"))

    def keep(sequence, number, projection, mounting):
        target = out / f"{sequence:02}_{number:06}.npz"
        if target.exists():
            return
        folder = f"dataset/sequences/{sequence:02}/"
        picture = Image.open(io.BytesIO(pictures.read(f"{folder}image_0/{number:06}.png")))
        points = np.frombuffer(scans.read(f"{folder}velodyne/{number:06}.bin"), np.float32).reshape(-1, 4)
        small, seen, index = shrink(picture, points, projection, mounting)
        partial = target.with_suffix(".part")
        with open(partial, "wb") as file:
            np.savez(file, picture=small, points=seen, index=index)
        partial.rename(target)

    with ThreadPoolExecutor(16) as pool:
        jobs = []
        for sequence in sequences:
            folder = f"dataset/sequences/{sequence:02}/"
            projection, mounting = read_calibration(calibration.read(folder + "calib.txt").decode())
            for number in range(0, sum(n.startswith(folder + "velodyne/") and n.endswith(".bin") for n in scans.entries), every):
                jobs.append(pool.submit(keep, sequence, number, projection, mounting))
        for done, job in enumerate(jobs, 1):
            job.result()
            if done % 200 == 0:
                print(f"{done} of {len(jobs)}", flush=True)


if __name__ == "__main__":
    main()
