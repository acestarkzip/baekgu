"""Offline tests for bench_target.py: python3 test_bench_target.py"""
import csv
import math
import tempfile
from pathlib import Path

import numpy as np

import bench_target as B

# the committed file is what the script makes now (a changed gait must not leave an old target behind)
t, y = B.targets()
with open(B.OUT) as f:
    rows = list(csv.DictReader(f))
have = np.array([[float(r[c]) for c in ("t_s",) + B.COLUMNS] for r in rows])
assert np.allclose(have, np.column_stack([t, y]), atol=6e-4), "run: python3 bench_target.py make"
assert abs(y[0]).max() < 1e-9 and abs(y[-1]).max() < 1e-9

# compare() recovers the acceleration limit and delay it was given, from a log in sts_char format
for accel, delay in ((19.5, 0.03), (39.0, 0.02)):
    pos = B.follow(y[:, 0], accel, delay)
    path = Path(tempfile.mkdtemp()) / "log.csv"
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("t", "goal", "pos"))
        for k in range(0, 500, 2):
            w.writerow((k / 1000, 2048, 2048))
        for k in range(0, len(pos), 2):
            w.writerow((0.5 + k / 1000, 2048 + round(y[k // 20, 0] / B.STEP), round(2048 + pos[k] / B.STEP)))
    a, d, rest = B.compare(path)
    assert abs(a / accel - 1) < 0.12 and abs(d - delay) < 0.011 and rest < 0.3, (accel, delay, a, d, rest)
print("bench target tests: OK")
