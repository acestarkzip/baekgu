"""Compare matched D2 runs without rewarding a robot for moving more slowly."""
import csv
import sys
from pathlib import Path

MOTIONS = dict(stop=None, forward="vx", backward="vx", left="vy", right="vy", turn="yaw")


def compare(path):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    data = {(int(r["grams"]), int(r["accel"]), int(r["seed"]), r["motion"]): r for r in rows}
    if len(data) != len(rows):
        raise ValueError("Duplicate condition")
    writer = csv.writer(sys.stdout)
    writer.writerow(["grams", "accel", "seed", "motion", "ref_grams", "ref_accel",
                     "overload_delta_pp", "fall_delta_pp", "breach_delta_pp",
                     "rms_p95_delta_pp", "signed_velocity_delta"])
    for key, candidate in sorted(data.items()):
        g, a, seed, motion = key
        if g == 2325 and a == 18:
            continue
        ref_g = 2325 if a == 18 else g
        ref = data.get((ref_g, 18, seed, motion))
        if ref is None:
            raise ValueError(f"Missing matched reference for {key}")
        axis = MOTIONS[motion]
        metrics = ["overload_pct", "fall_pct", "breach_pct", "rms_p95"]
        if axis:
            metrics.append(axis)
        diffs = [round(float(candidate[m]) - float(ref[m]), 6) for m in metrics]
        writer.writerow([*key, ref_g, 18, *diffs] + ([] if axis else [""]))


if __name__ == "__main__":
    compare(Path(sys.argv[1]))
