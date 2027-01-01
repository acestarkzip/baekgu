"""Export only derived metrics from completed D2 evaluations. No host paths or logs."""
import argparse
import csv
import json
import math
from pathlib import Path

CASES = "stop forward backward left right turn".split()
SERIES = {
    "mass40": ("d2-20270101-rms40", 40000, 2500),
    "guard": ("d2-20270101-rms50", 50000, 1000),
    "retry": ("d2-20270101-rms50-500mib", 50000, 500),
    "design": ("d2-preprint50-0101", 50000, 500),
}
RUN = "series id n grams accel seed dx_mm delay_max speed_scale stops guard_mib min_free_mib seconds outcome".split()
MOTION = ("series id motion fell_count overload_count leg_out_count hip_out_count any_out_count "
          "stop_angle_count clean_count worst_joint rms_group_pct rms_p95_pct rms_max_pct vx vy yaw").split()


def extract(series, z):
    _, n, guard = SERIES[series]
    if (z["mode"], z["n"], z["t"]) != ("lean50p8", n, 10):
        raise ValueError("Unexpected configuration")
    if z.get("min_free_mib", guard) != guard:
        raise ValueError("Unexpected VRAM guard")
    if z["ok"] != (z["reason"] == "done") or not math.isfinite(z["elapsed"]):
        raise ValueError("Inconsistent outcome")
    run = [series, z["id"], n, z["total_g"], z["accel"], z["seed"],
           z.get("dx_mm", 0), z.get("delay_max", 2), z.get("speed_scale", 1.0),
           z.get("stops", 0), guard, z["min_free"], round(z["elapsed"], 3), z["reason"]]
    rows = []
    if not z["ok"]:
        return run, rows
    if z["min_free"] < guard or set(z["cases"]) != set(CASES):
        raise ValueError("Incomplete run or insufficient free memory")
    for name in CASES:
        c, q = z["cases"][name], z["diag"][name]
        if q["timeouts"] or q["invalid_samples"]:
            raise ValueError("Invalid motion samples")
        counts = [c["robots_fell"], q["over_envs"], q["breach_envs"]]
        if series == "design":
            counts.extend(q[k] for k in ("hip_out", "any_out", "at_stop", "clean"))
        if not all(isinstance(v, int) and 0 <= v <= n for v in counts):
            raise ValueError("Invalid robot count")
        values = [c["rms_pct"], q["rms_p95"], q["rms_max"], q["vx"], q["vy"], q["yaw"]]
        if not all(map(math.isfinite, values)):
            raise ValueError("Non-finite measurement")
        rows.append(run[:2] + [name] + counts + [""] * (7 - len(counts)) +
                    [q["worst"]] + [round(v, 6) for v in values])
    return run, rows


def export(root, out):
    runs, motions = [], []
    for series, (folder, _, _) in SERIES.items():
        paths = sorted((root / folder).glob("runs/*/result.json"))
        if not paths:
            raise ValueError(f"No saved results for {series}")
        for path in paths:
            z = json.loads(path.read_text())
            if z["id"] != path.parent.name:
                raise ValueError("Mismatched run ID")
            run, rows = extract(series, z)
            runs.append(run)
            motions.extend(rows)
    out.mkdir(parents=True, exist_ok=True)
    for name, header, data in [("runs", RUN, runs), ("motions", MOTION, motions)]:
        with (out / (name + ".csv")).open("w", newline="") as f:
            csv.writer(f, lineterminator="\n").writerows([header] + data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    export(args.root, args.out)
