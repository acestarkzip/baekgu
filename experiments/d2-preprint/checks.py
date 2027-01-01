"""Offline LF v0.3 checks. Angles in radians, mesh coordinates in mm."""
import csv
import hashlib
import math
import struct
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "hardware/d2"
# Hip angle is positive outwards. The mirrored right side is a hypothesis.
WORK = ((-.25, .35), (-.05, .70), (-1.20, -.30))
STOPS = ((-.27, .37), (-.10, .75), (-1.23, -.265))


def classify(hip, thigh, knee, *, right=False):
    angles = (-hip if right else hip, thigh, knee)
    if not all(map(math.isfinite, angles)):
        raise ValueError("Invalid joint angle")
    outside = [x < lo or x > hi for x, (lo, hi) in zip(angles, WORK)]
    stop = any(x <= lo or x >= hi for x, (lo, hi) in zip(angles, STOPS))
    return outside[0], any(outside[1:]), stop


def mesh(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if not count or len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid binary STL: {path.name}")
    edges = Counter()
    rounded = Counter()
    vertices = set()
    degenerate = 0
    for row in struct.iter_unpack("<12fH", data[84:]):
        if not all(map(math.isfinite, row[3:12])):
            raise ValueError("Invalid vertex")
        points = [row[i:i+3] for i in (3, 6, 9)]
        vertices.update(points)
        p, q, r = [tuple(round(t, 9) for t in v) for v in points]
        x, y, z = (b - a for a, b in zip(p, q))
        u, v, w = (b - a for a, b in zip(p, r))
        degenerate += math.hypot(y*w-z*v, z*u-x*w, x*v-y*u) < 1e-10
        edges.update(zip(points, points[1:] + points[:1]))
        rounded.update(((p, q), (q, r), (r, p)))

    def unmatched(counter):
        return sum(n != 1 or counter[b, a] != 1 for (a, b), n in counter.items())

    dims = [round(max(axis)-min(axis), 3) for axis in zip(*vertices)]
    return [path.name, count, *dims, degenerate, unmatched(edges), unmatched(rounded),
            hashlib.sha256(data).hexdigest()]


def inventory():
    for directory in ("print_I", "leg_lf"):
        for path in sorted((ROOT / directory / "stl").iterdir()):
            if path.suffix.lower() == ".stl":
                yield mesh(path)


if __name__ == "__main__":
    import sys
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow("file triangles x_mm y_mm z_mm degenerate raw_edges rounded_edges sha256".split())
    writer.writerows(inventory())
