#!/usr/bin/env python3
"""Same starts, same margin: CBF, the controller before and after 2027-01-02, and ORCA. Planar disks, no ROS, no walking.

    python3 compare_modes.py /tmp/scenario_eval result.csv [--first-seed 30000] [--trials 200] [--only fourway4:all]

Needs scenario_eval built with RVO2 (see experiments/swarm-control/orca_comparison_20270102.md). One CSV row per layout,
condition and mode. Seeds 100-149 were used to choose settings, so they are refused here.
"""
import argparse
import csv
import subprocess
from concurrent.futures import ThreadPoolExecutor

LAYOUTS = ("crossing3", "headon2", "wrongside3", "fourway4", "circle6", "random5", "random10")
# margin m, delay in 20 ms steps, loss, body speed / command, position noise m, speed noise m/s
CONDITIONS = {"clean": (0.02, 0, 0, 1, 0, 0), "messages": (0.05, 5, 0.3, 1, 0.02, 0.03), "slow": (0.05, 0, 0, 0.6, 0, 0),
              "all": (0.05, 5, 0.3, 0.6, 0.02, 0.03)}
MODES = {"cbf": ("cbf",), "brake_before": ("brake", "ratio=0", "wait=0"), "brake": ("brake",), "orca": ("orca", "ratio=0"), "orca_ratio": ("orca",)}


def run(exe, layout, condition, mode, seed, trials):
    margin, late, loss, follow, noise, speed_noise = CONDITIONS[condition]
    name, *extra = MODES[mode]
    out = subprocess.run([exe, layout, name, *map(str, (margin, late, loss, follow, noise, seed, trials)), f"speed_noise={speed_noise}", *extra],
                         capture_output=True, text=True, check=True).stdout.splitlines()
    rows = list(csv.DictReader(out))
    times = [float(r["time_s"]) for r in rows if r["success"] == "1"]
    return dict(layout=layout, condition=condition, mode=mode, first_seed=seed, trials=len(rows), success=len(times),
                overlap=sum(r["overlap"] == "1" for r in rows), mean_time_s=round(sum(times) / len(times), 2) if times else "",
                min_center_distance_m=min(float(r["min_center_distance_m"]) for r in rows),
                max_guard_change_mps=max(float(r["max_guard_change_mps"]) for r in rows))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("exe")
    p.add_argument("out")
    p.add_argument("--first-seed", type=int, default=30000)
    p.add_argument("--trials", type=int, default=200)
    p.add_argument("--only", help="LAYOUT:CONDITION")
    p.add_argument("--jobs", type=int, default=2)
    a = p.parse_args()
    if a.first_seed < 150 and a.first_seed + a.trials > 100:
        p.error("seeds 100-149 were used to choose the settings")
    cells = [tuple(a.only.split(":"))] if a.only else [(x, c) for c in CONDITIONS for x in LAYOUTS]
    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(lambda j: run(a.exe, *j, a.first_seed, a.trials), [(*c, m) for c in cells for m in MODES]))
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
