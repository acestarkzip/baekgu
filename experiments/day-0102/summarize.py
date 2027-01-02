"""Build the public aggregate from a local day0102 archive. No raw logs exported."""
import csv
import json
import math
import sys
from pathlib import Path

root = Path(sys.argv[1])
plan = json.loads((root / "queue.json").read_text())
with (root / "summary.csv").open() as f:
    trials = list(csv.DictReader(f))
assert len(plan) == len(trials) == len({row["case"] for row in trials}) == 38
writer = csv.writer(sys.stdout, lineterminator="\n")
writer.writerow(["case", "seed", "n", "no_progress", "yaw_over_90", "side_over_1m",
                 "sum_x_m", "max_rms_pct", "peak_1s_pct"])
for trial, planned in zip(trials, plan):
    name = trial["case"]
    assert name == planned[0]
    result = json.loads((root / (name + ".json")).read_text())
    run = root / result["folder"]
    assert json.loads((run / "monitor.json").read_text())["state"] == "done"
    with (run / "samples.csv").open() as f:
        rows = list(csv.DictReader(f))
    n, seed = int(trial["n"]), int(trial["seed"])
    assert len(rows) == n and all(int(r["seed"]) == seed+i for i, r in enumerate(rows))
    for column, key in [("fell", "falls"), ("joint_out", "joint_out"), ("coupling_out", "coupling_out")]:
        assert sum(r[column] == "True" for r in rows) == int(trial[key])
    rms = [float(r["rms_pct"]) for r in rows]
    assert abs(max(rms)-float(trial["max_rms"])) < .001
    assert sum(v > 100 for v in rms) == int(trial["overload"])
    if trial["mode"] == "forward":
        x = [float(r["distance_m"]) for r in rows]
        failed = sum(v <= 0 for v in x)
        assert failed == int(trial["direction_or_stop_fail"])
        writer.writerow([name, seed, n, failed,
                         sum(abs(float(r["yaw_rad"])) > math.pi/2 for r in rows),
                         sum(abs(float(r["delta_y_m"])) > 1 for r in rows),
                         round(math.fsum(x), 6), max(rms), trial["peak_1s_pct"]])
