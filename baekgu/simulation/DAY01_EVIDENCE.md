# DAY 01 evidence and next experiments — 2026-12-18 KST

## User-reported Ubuntu evidence (not CI or independently executed here)

Tested source commit: 7ffe11fe7f3b62cf97235021db6e53311867586a.
Main baseline: 73882964cd88887405d5ac7ced311d5889f7b292.
Isaac Sim 5.1.0 / Isaac Lab 2.3.2 / Ubuntu 24.04.5 LTS.
Run directory reported by operator: ~/baekgu_runs/g01_WWQsHt.

| Subtest | Status | Evidence |
|---|---|---|
| Cosmetic generator | PASS | Operator console: GENERATED baekgu.urdf; COLOR_ONLY_CHECK=PASS; generator checks XML excluding color and copied mesh hashes |
| White shell render | PASS (visual only) | Operator screenshot ~09:49 KST, white shell and four legs visible |
| Fixed-base joint smoke | PASS | Operator console 09:46 KST, JOINT_SMOKE PASS 12/12; joints.csv |
| Free-base stance appearance | observed | Operator screenshot ~09:51 KST shows upright white robot on plane; final terminal result absent in supplied excerpt |
| 30 s stance metrics | NOT_VERIFIED | stand.csv not supplied; run stand_report.py on original CSV |
| Repeated stance, contact, balance, gait | NOT_RUN | New code, Ubuntu execution pending |
| Full G01 | NOT_RUN | No complete repeated/contact/geometry evidence |

Joint response (rad), copied from operator console (rounded):
    
| Joint | Delta | Final absolute error |
|---|---:|---:|
| lb_shoulder | .0999 | .0009 |
| lf_shoulder | .0999 | .0009 |
| rb_shoulder | .0999 | .0007 |
| rf_shoulder | .0999 | .0007 |
| lb_thigh | .0996 | .0008 |
| lf_thigh | .0996 | .0008 |
| rb_thigh | .0996 | .0008 |
| rf_thigh | .0996 | .0008 |
| lb_shin | .1000 | .0002 |
| lf_shin | .1000 | .0002 |
| rb_shin | .1000 | .0002 |
| rf_shin | .1000 | .0002 |

Max .0009 rad (~.052 deg), mean .0006 rad (~.034 deg).
These are fixed-base final tracking errors, not real servo measurements.
Raw logs/screenshots remain with operator; this is a transcription, not a raw artifact archive.
PCIe/IOMMU/Fabric/PhysX warnings appeared; no driver changes authorized.

## Upstream analysis

At main baseline, software/yertle_ui/yertle_ui.py gaitCalc (around lines
1006–1021) creates diagonal sin/cos foot offsets. Its thread uses slider
settings and IMU PID; arrow-key controls around 1341–1367 change forward and
lateral stride and reset on release. It also contains serial/UDP controls.
Do not run that UI as part of these simulation-only tests. The existing
learning/yertle_env.py step (around 278–286) adds bounded joint residuals
to DEFAULT_STANCE. isaac_lab/yertle_cfg.py uses shoulder 0, thigh -.6,
shin .9 rad, 25/0.5 gains, 3 Nm and 10 rad/s simulation caps.

The new pure Python gait is inspired by the upstream diagonal phase pattern,
not a port of its IK or PID controller. Crawl duty .78, period 3.2 s;
trot duty .55, period 2 s. Requested left/right uses opposite stride signs
on the two sides (yaw, not lateral translation). Stop returns nominal stance.
All five commands require physical simulation verification; direction and
foot clearance are not proven by phase math.

## Execute on Ubuntu

Use the existing generated white USD and a separate detached worktree of the
new PR head. Close other Isaac Sim processes normally. Never overwrite CSVs.

1. Run stand_report.py against original stand.csv. A complete 3600 sample
   file at 120 Hz is required. This reproduces the smoke thresholds only.
2. Run experimental_gait.py for pure Python phase tests.
3. Run g01_contact_gait.py --mode repeat --trials 10 --headless.
4. If all 10 pass, run --mode balance (4 separate leg lifts).
5. If all 4 pass, run --mode gait --gait crawl --command forward.
   Then try backward, left, right, stop separately, and trot only after crawl
   evaluation. Each run needs its own --out directory.
6. Keep CSV + summary JSON locally; share summaries and failure details.

The contact script uses the Isaac Lab 2.3.2 ContactSensor net normal force
on each reported rigid body. Self-collision remains disabled. Shin contact
is only a foot proxy (not toe-only detection); missing upstream collision
shapes cannot be detected. All non-shin reported contacts >=1 N stop a
trial. After 2 s settle, 95% four-shin support required for repeated stance.
Balance requires >=80% three-other-shin support and lifted-shin unloaded in
the central hold, and >=95% recovered four-shin support. These are proposed
diagnostic thresholds; they do not replace G01 acceptance. Gait direction
thresholds are 3 cm translation or .1 rad yaw, plus recovery and tilt.
No clearance, slip or real-world validation is claimed.

No CAD/URDF/firmware edits, no hardware I/O, no purchase approval. Full G01
requires further geometry, self-contact, and evidence review; do not mark
PASS solely from the new diagnostic output.
