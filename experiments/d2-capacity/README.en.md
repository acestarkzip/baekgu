# BAEKGU D2 parallel evaluation

[한국어](README.md) · **English**

> **Legacy D2 experiment** · The [current unit 1 crawl](../unit1-isaac-0101/README.md) uses different motions and controls.

> Follow-up on January 1: [50,000 environments completed on seeds 17 and 19](../d2-preprint/README.en.md) with a 500 MiB guard. The original study below used 2,500 MiB.

On one RTX 5070 Ti Laptop 12 GB, **43,000** simulated robots completed all six motions on three seeds. **31,232** environments gave the highest throughput. We selected **40,000** for large load comparisons.

## Results and operating choice

From December 31, 2026 to January 1, 2027 we evaluated a fixed policy in independent environments. These measurements exclude swarm interactions and training updates. An earlier 64-environment evaluation does not establish a speedup.

| Environments | Environments/s | Minimum free MiB |
|---:|---:|---:|
| 31,232 | 19.110 | 4,674 |
| 35,000 | 18.880 | 3,928 |
| 37,000 | 18.843 | 3,398 |
| 40,000 | 18.918 | 3,204 |
| 43,000 | 19.068 | 2,693 |

Throughput divides the combined environments on seeds 17 and 19 by total wall time including startup and shutdown. Free VRAM is the minimum sampled about every two seconds across completed runs, including seed 23 where available. Both finalists completed all three seeds. Within 3% of the faster finalist we preferred more headroom. The 40,000 run was about 0.8% slower with 511 MiB more headroom. This operational rule does not establish statistical significance. The fastest size also met the 3 GiB headroom criterion.

The direct configuration completed 35,000 but stopped at 40,000 with 2,348 MiB free. We tuned PhysX buffers and the initial heap. With full contact reporting, lean50p8 used 1,048,576 rigid contacts, 262,144 patches, 524,288 aggregate found/lost pairs, a 16 MiB initial heap and eight partitions. We checked buffer statistics and physics warnings. The 2,500 MiB guard stopped 45,000 and 50,000 at 2,310 and 2,118 MiB free. These stops do not establish an out-of-memory limit. Two partitions and selective reporting did not improve the 50,000 stop value. Fabric cloning failed sensor initialization at 8,192.

## Load evidence and reproduction

Across three runs of 40,000 per motion, the percentages of environments falling at least once and exceeding the assumed 0.98 N·m RMS reference on any of 12 servo axes were as follows.

| Motion | Fell (%) | Over reference (%) |
|---|---:|---:|
| Stop | 1.040 | 27.558 |
| Forward | 3.478 | 36.818 |
| Backward | 0.034 | 38.546 |
| Left | 1.975 | 45.032 |
| Right | 0.266 | 50.362 |
| Turn | 0.042 | 42.695 |

Run `python3 experiments/d2-capacity/summarize.py` from the repository root. Join [runs](runs.csv) and [motions](motions.csv) by ID. Rankings exclude two-second probes, incomplete trials and other configurations. The range count tracks thigh angles outside −0.05 to 0.70 rad or knee angles outside −1.20 to −0.30 rad. Velocities use m/s and yaw rate uses rad/s.

Isaac Sim 5.1 and Isaac Lab 2.3.2 used base commit `0e1e369011ec7745e7152b52236e10e901c0e080` with local instrumentation, the [evaluator](../servo-c018/eval_walk_load.py) and [D2 linkage](../gait-c018/linkage/step_d/linkage_sweep_D2.csv). Total mass was 2.325 kg with shoulder mass redistribution, zero base shift, 0.20 m/s forward command, 18 rad/s² acceleration setting and one to two control steps of delay. Physics and control periods were 5 and 20 ms. Each motion used one second of settling and ten of evaluation. Policy array SHA-256 is `faf1d0a77682ce79ce7016f07d8186584a1c9a17a23f6ccbc6e1e6fd177f15df`. Public aggregates support recalculation only. Local policy files, the instrumented runtime and raw logs are excluded.

Use these simulation results as a baseline for speed, falls and overload at 3 kg total mass. They do not establish hardware safety.

## Follow-up comparison

With the local aggregate available, run `python3 compare_load.py comparison.csv` here. Columns are grams, accel, seed, motion, fall_pct, overload_pct, rms_p95, breach_pct, vx, vy and yaw. The 3,000 g sensitivity case adds 675 g at the base relative to the reference. Actual mass distribution remains unknown.

At 18 rad/s² the reference is 2,325 g. At 14 or 22 rad/s² the reference is 18 rad/s² at the same mass. Differences are candidate minus reference for matching seeds and motions. Review signed velocity, falls and range violations alongside overload. Follow-up runs are outside the ranking.
