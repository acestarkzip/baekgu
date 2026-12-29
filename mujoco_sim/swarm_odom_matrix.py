#!/usr/bin/env python3
"""Small sequential simulation-only sweep; ROS 2 and MuJoCo required for execution."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

GAPS = (0.8, 0.9, 1.0)
SEEDS = (10, 20, 30)


def read_trajectory(path):
    with path.open(newline="") as stream:
        return {round(float(r["sim_time_s"]), 5): r for r in csv.DictReader(stream)}


def summarize(case, result, rows, oracle_rows=None):
    """Calculate sampled, pre-fault metrics; absence of samples stays explicit."""
    subset = [r for t, r in rows.items() if 3 <= t < 11 and r["mode"] == "follow"]
    speeds = [float(r["follower_cmd_mps"]) for r in subset]
    gaps = [float(r["leader_oracle_x_m"]) - float(r["follower_oracle_x_m"]) for r in subset]
    out = dict(case=case, smoke_pass=result["smoke_pass"], fault_exercised=result["fault_exercised"],
               contact_physics_steps=result["cross_contact_physics_steps"],
               min_base_distance_m=result["min_base_center_distance_m"],
               min_height_m=min(result["min_body_height_m"].values()),
               follower_forward_m=result["follower_forward_m"],
               first_zero_mode=result["first_zero_mode"], final_mode=result["final_mode"],
               first_stale_wall_after_fault_s=result["first_stale_wall_after_fault_s"],
               recorded_follow_samples=len(subset),
               at_speed_cap_samples=sum(abs(v - .1) < 1e-6 for v in speeds),
               true_x_gap_rmse_from_goal_m=math.sqrt(sum((g - .8)**2 for g in gaps) / len(gaps)) if gaps else None,
               odometry=result.get("odometry"))
    if oracle_rows is not None:
        times = [t for t, r in rows.items() if 3 <= t < 11 and r["mode"] == "follow"
                 and t in oracle_rows and oracle_rows[t]["mode"] == "follow"]
        diff = [abs(float(rows[t]["follower_cmd_mps"]) - float(oracle_rows[t]["follower_cmd_mps"])) for t in times]
        out["paired_recorded_samples"] = len(times)
        out["command_abs_diff_mean_mps"] = sum(diff) / len(diff) if diff else None
        out["command_abs_diff_max_mps"] = max(diff) if diff else None
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--world", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True, help="new directory outside the repository")
    args = p.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "215" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        p.error("use isolated ROS_DOMAIN_ID=215 and ROS_LOCALHOST_ONLY=1, hardware disconnected")
    repo = Path(__file__).resolve().parents[1]
    world = args.world.resolve(strict=True)
    out = args.out.resolve()
    if out == repo or repo in out.parents:
        p.error("output must be outside the repository")
    out.mkdir(parents=True, exist_ok=False)
    digest = hashlib.sha256(world.read_bytes()).hexdigest()
    script = Path(__file__).with_name("swarm_ros_smoke.py")
    cases = [(gap, "oracle", None, "pose") for gap in GAPS]
    cases += [(gap, "leg_odom", seed, "pose") for gap in GAPS for seed in SEEDS]
    cases += [(0.9, "leg_odom", seed, "clock") for seed in SEEDS]
    baseline = {}
    results = []
    for gap, source, seed, fault in cases:
        name = f"gap{int(round(gap * 100)):03d}_{source}_{fault}"
        if seed is not None:
            name += f"_seed{seed}"
        dest = out / name
        cmd = [sys.executable, str(script), "--world", str(world), "--out", str(dest),
               "--pose-source", source, "--fault", fault, "--initial-gap", str(gap)]
        if seed is not None:
            cmd += ["--sensor-seed", str(seed)]
        print(f"RUN {len(results)+1}/{len(cases)} {name}", flush=True)
        try:
            with (out / (name + ".log")).open("w") as log:
                proc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=90, check=False)
            result = json.loads((dest / "result.json").read_text())
            if (not isinstance(result.get("smoke_pass"), bool)
                or result.get("world_sha256") != digest or result.get("fault") != fault
                or result.get("initial_gap_m") != gap
                or (seed is not None and result.get("sensor_seeds") != {"baekgu": seed, "hwanggu": seed + 1})
                or proc.returncode not in (0, 1)
                or (proc.returncode == 0) != result["smoke_pass"]):
                raise ValueError("inconsistent result metadata or exit status")
            rows = read_trajectory(dest / "trajectory.csv")
            if source == "oracle":
                baseline[gap] = rows
            case = {"gap_m": gap, "source": source, "sensor_seed": seed, "fault": fault}
            row = summarize(case, result, rows, baseline.get(gap) if source == "leg_odom" and fault == "pose" else None)
            results.append(row)
            print(f"  scenario={'OK' if row['smoke_pass'] else 'NEEDS_REVIEW'} "
                  f"follow_samples={row['recorded_follow_samples']} contact_steps={row['contact_physics_steps']} "
                  f"min_height={row['min_height_m']:.3f}m mode={row['final_mode']}", flush=True)
        except (OSError, ValueError, KeyError, TypeError, subprocess.TimeoutExpired, json.JSONDecodeError) as exc:
            partial = {"completed": results, "failed_case": name, "error": str(exc), "world_sha256": digest}
            (out / "partial.json").write_text(json.dumps(partial, indent=2, allow_nan=False) + "\n")
            print(f"MATRIX_INCOMPLETE {name}: {exc}\nLOG: {out / (name + '.log')}", flush=True)
            return 1
    report = {"world_sha256": digest, "trials": results,
              "limitations": ["two robots, one simulator process; known initial pose",
                              "synthetic joint/gyro errors and simulated roll/pitch; not physical sensing or SLAM",
                              "minimum height is not a validated fall detector; contact is simulated",
                              "trajectory comparison uses subsampled independent closed-loop runs",
                              "smoke_pass is not an odometry accuracy or physical safety gate"]}
    (out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    ok = sum(r["smoke_pass"] for r in results)
    print(f"MATRIX_COMPLETED {len(results)} runs; smoke_pass={ok}/{len(results)}; execution completed, not a quality gate")
    print(f"RESULTS: {out}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
