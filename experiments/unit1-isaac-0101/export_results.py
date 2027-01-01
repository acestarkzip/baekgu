"""Export scalar evidence from completed Isaac Lab trials. No raw logs or identifiers."""

import argparse
import csv
import json
import math
from pathlib import Path

FIELDS = """job n seed mass cap hip_height sway base_dx_mm seconds speed falls joint_out coupling_out overload mean_cm max_rms p95_rms min_free_mib gpu_peak_c cpu_peak_c both link_first same_ms fall_first peak_seed peak_joint""".split()


def read(path):
    return json.loads(path.read_text())


def extract(folder):
    stats = read(folder / "monitor.json")
    if stats["state"] != "done":
        return None
    z = read(folder / "result.json")
    if z["seconds"] != 14 or z["speed"] != 0.033 or stats["min_free"] < 500:
        raise ValueError(f"Unexpected workload or memory margin in {folder.name}")
    with (folder / "samples.csv").open() as f:
        rows = list(csv.DictReader(f))

    def require(ok):
        if not ok:
            raise ValueError(f"Inconsistent evidence in {folder.name}")

    require(len(rows) == z["n"] and all(int(r["seed"]) == z["seed"] + i for i, r in enumerate(rows)))
    for k, dst in [("fell", "falls"), ("joint_out", "joint_out"), ("coupling_out", "coupling_out")]:
        require(all(r[k] in {"True", "False"} for r in rows))
        require(sum(r[k] == "True" for r in rows) == z[dst])
    rms = sorted(float(r["rms_pct"]) for r in rows)
    require(all(math.isfinite(x) for x in rms))
    require(sum(x > 100 for x in rms) == z["overload"])
    require(abs(rms[-1] - z["max_rms"]) < 0.0001)
    p = 0.95 * (len(rms) - 1)
    require(abs(rms[int(p)] + (p - int(p)) * (rms[math.ceil(p)] - rms[int(p)]) - z["p95_rms"]) < 0.002)
    mean = sum(float(r["distance_m"]) for r in rows) / len(rows)
    require(abs(mean - z["mean"]["distance_m"]) < 1e-5)
    out = {k: z[k] for k in FIELDS[1:14]}
    peak = max(rows, key=lambda row: float(row["rms_pct"]))
    out.update(
        peak_seed=peak["seed"],
        peak_joint=peak["worst_joint"],
        job=folder.name,
        mean_cm=round(mean * 100, 5),
        max_rms=round(z["max_rms"], 5),
        p95_rms=round(z["p95_rms"], 5),
        min_free_mib=stats["min_free"],
        gpu_peak_c=stats["peak_C"],
        cpu_peak_c=stats.get("cpu_peak_C", ""),
    )
    if (folder / "events.csv").exists():
        with (folder / "events.csv").open() as f:
            events = list(csv.DictReader(f))
        require(len(events) == len(rows))
        diffs = []
        for a, b in zip(events, rows):
            x, y = int(a["first_link_ms"]), int(a["first_fall_ms"])
            require(
                a["seed"] == b["seed"]
                and (x >= 0) == (b["coupling_out"] == "True")
                and (y >= 0) == (b["fell"] == "True")
            )
            if min(x, y) >= 0:
                diffs.append(y - x)
        out.update(
            both=len(diffs),
            link_first=sum(v > 0 for v in diffs),
            same_ms=diffs.count(0),
            fall_first=sum(v < 0 for v in diffs),
        )
    return out


def export(root, dest):
    records = []
    for p in sorted(root.glob("*/monitor.json")):
        r = extract(p.parent)
        if r:
            records.append(r)
    if not records:
        raise ValueError("No completed trials")
    with dest.open("w", newline="") as f:
        writer = csv.DictWriter(f, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.root, args.output)
