"""Summarize 6,000 scenario_eval batch CSVs from the night run."""
import csv
import sys
from collections import defaultdict
from pathlib import Path


def summarize(folder):
    groups = defaultdict(dict)
    files = sorted(folder.glob("*.csv"))
    if len(files) != 6000:
        raise ValueError("Expected 6,000 ten-trial batches")
    for path in files:
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        if len(rows) != 10:
            raise ValueError(path)
        for row in rows:
            key = tuple(row[k] for k in (
                "layout", "mode", "margin_m", "late_ms", "loss", "follow", "noise_m"))
            seed = int(row["seed"])
            if seed in groups[key]:
                raise ValueError(f"Duplicate seed in {path}")
            groups[key][seed] = row
    if len(groups) != 60:
        raise ValueError("Expected 60 conditions")
    for key, trials in sorted(groups.items()):
        if set(trials) != set(range(20000, 21000)):
            raise ValueError(key)
        success, overlap, arrived = (
            sum(int(r[k]) for r in trials.values())
            for k in ("success", "overlap", "arrived")
        )
        nearest = min(float(r["min_center_distance_m"]) for r in trials.values())
        yield (*key, len(trials), success, overlap, len(trials) - arrived, nearest)


if __name__ == "__main__":
    results = list(summarize(Path(sys.argv[1])))
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow("layout mode margin_m late_ms loss follow noise_m n success overlap timeout min_center_distance_m".split())
    writer.writerows(results)
