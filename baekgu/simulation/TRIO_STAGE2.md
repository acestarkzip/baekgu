# BAEKGU TRIO stage 2 — simulation only
Baseline: PR #1 head 97cec0a9316dedd258e07a7cf21e238dd8ddf1e2. Original CAD/STL/URDF/firmware and v05 diagnostics unchanged. User screenshot confirms three shell colors rendered, not movement. Prior v041 stand failed speed (10.371/10.356 rad/s) despite low RMS. No purchase or merge.
 
## Ubuntu run (Isaac Lab 2.3.2 / Sim 5.1)
Close all Isaac Sim windows and other tests first. No Mac installation. New detached worktree protects current checkout; do not overwrite evidence. Use the same variant (control 4/0 or solver 8/2) through all stages. Default control; solver is a separate experiment, not an approved fix.
 
    cd ~/projects/baekgu
    git fetch origin feat/baekgu-trio-stage2
    mkdir -p ~/baekgu_runs
    WT=$(mktemp -d "$HOME/baekgu_runs/trio_src_XXXXXX")
    git worktree add --detach "$WT" FETCH_HEAD
    cd "$WT"
    python3 -m py_compile baekgu/simulation/trio_stage2.py baekgu/simulation/run_trio_stage2.py baekgu/control/trio_ros_contract.py
    python3 baekgu/control/trio_ros_contract.py
    python3 baekgu/control/experimental_gait.py
    RUN=$(mktemp -d "$HOME/baekgu_runs/trio_XXXXXX")
    rmdir "$RUN"
    python3 baekgu/simulation/run_trio_stage2.py prepare --run "$RUN"
    python3 baekgu/simulation/run_trio_stage2.py joints --run "$RUN"
 
Only after joints execution.json PASS:
 
    python3 baekgu/simulation/run_trio_stage2.py stand --run "$RUN" --trials 10
 
Only after stand execution.json PASS:
 
    python3 baekgu/simulation/run_trio_stage2.py balance --run "$RUN"
 
Only after balance execution.json PASS:
 
    python3 baekgu/simulation/run_trio_stage2.py gait --run "$RUN"
 
GUI default; optional --headless for diagnostics. For a one-trial exploratory stand use --trials 1 (cannot unlock balance, use a new run for 10). Each stage writes summary.json, trace CSV, execution.json, console log; do not reuse failed directories. If no summary exists inspect console log. Ctrl+C invokes supervisor cleanup of its own child process group, not arbitrary external processes. A close timeout is BLOCKED even when physics passes. Convert attempts also require normal process exit. Shared servo.lock prevents concurrent cooperative supervisors; process scan is best effort, not a global GPU lock. Runtime APIs and performance unverified.
 
## Criteria
- 36 individually actuated joints: 12 per robot; +0.10 rad target, delta >=0.04, final error <=0.05, other robots' maximum final joint delta <=0.05 rad. This is fixed-base final response isolation, not full dynamic independence.
- Free stand: 3600 samples/robot/trial at 120 Hz including landing; 10 trials all three must pass; RMS roll and pitch <=5 deg, final 1 s height range <=0.02 m, no height below 0.12 m, no abs tilt >45 deg, no measured joint speed >10.1 rad/s, joint hard-limit tolerance 0.02 rad. 3 Nm cap, 10 rad/s configured cap, Kp25 Kd0.5, original nominal pose. No threshold relaxation.
- Contact gate: all mapped links measured; non-shin >=1 N stops; four-shin support >=95% after 2 s. Shin contact is a proxy, no toe geometry or collision partner identification, self-collision disabled as before. Pairwise base separation >=0.35 m diagnostic only.
- Balance: four separate 7 s leg-lift cases; central hold >=80% three other shins supported and lifted shin unloaded; final 1 s >=95% four-support. RMS <=10 deg, drift <=0.02 m and same speed/stop thresholds.
- Gait: 15 s simultaneous crawl forward (2 s settle, 10 s ramped walk, 3 s recover), phase offset 0/.2/.4 s; each >=0.03 m displacement along initial heading, final 1 s >=95% support, RMS <=10 deg, same speed/stop thresholds. Not leader-follower, no navigation or RL.
- PD demand saturation and net normal magnitudes logged, not measured drive torque. No physical torque, thermal, motor qualification or full G01 PASS. Asset identity hashes each converted directory; external USD dependencies are not recursively resolved. Prior stage summary and normal shutdown required.
 
## ROS 2 dry-run foundation
No ROS installation or hardware communication. Existing ROS 2 environment only, separate from simulator, optional isolated domain:
 
    export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1
    python3 baekgu/control/trio_ros_contract.py --ros-probe
 
In another terminal source the existing ROS 2 setup, export the same environment, run:
 
    ros2 topic echo /trio_preview/baekgu/requested_motion
 
In a third terminal with same environment:
 
    ros2 topic pub -r 10 /baekgu/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.0}}'
 
Stop publisher with Ctrl+C; expected dry-run output stop after 0.5 s. Other robots stay stop. No DDS/ROS runtime verified. Domain isolation is best effort and does not replace physical network isolation.
 
Planned /{robot}/odom (nav_msgs/Odometry), TF frames {robot}/odom and {robot}/base_link, /{robot}/joint_states, rosbag2 capture; not implemented or published yet. Requested motion categories are not measured velocity tracking. Mixed linear/yaw, lateral or out-of-range input fails to stop. No ROS-to-physics bridge until gait qualification.

## 2026-12-18 shutdown retry
Operator second joint run: physics PASS, CLOSE_TIMEOUT_CLEANUP, exit -15, no remaining group, close_returned false. This is not normal shutdown. Root cause inside Kit remains unverified.
Use a new run path, retain all previous output, reuse the exact converted asset directory only if hashes match the source joint summary and all conversions exited normally. This creates a symlink to the original assets; keep the original directory intact. It does not copy prior joint evidence or change the gate. New joint run is required. The default normal-close grace is now 120 s (20/60/120/180 selectable), independent of physics criteria. Headless is recommended for intermediate stages; no forced exit is counted as PASS.
 
    OLD="$HOME/baekgu_runs/trio_XUyDw1"
    RUN=$(mktemp -d "$HOME/baekgu_runs/trio_XXXXXX")
    rmdir "$RUN"
    python3 baekgu/simulation/run_trio_stage2.py prepare --run "$RUN" --reuse-prepared "$OLD"
    python3 baekgu/simulation/run_trio_stage2.py joints --run "$RUN" --headless
 
Proceed only after new execution.json PASS. No change to simulation script, motor caps, or previous-stage acceptance. No purchase or merge. Actual Kit shutdown still requires local verification.

## STOP callback diagnosis and close-only probe
Latest operator run: joint sweep physics PASS; four 30 s traceback dumps inside
SimulationContext._app_control_on_stop_handle_fn -> render, called by SimulationApp.close.
120 s close timeout; exit -15; group_remaining false. Keep this evidence blocked.
Before close, set the existing instance's _disable_app_control_on_stop_handle flag
only at teardown, after measurements are complete; do not change the installed SDK.
This private API workaround is version-sensitive. Full Kit cleanup remains enabled.
Run close_probe in a fresh run with verified reused assets. It initializes the same
three fixed articulations and advances 120 steps, then tries the normal close.
Its PASS is a shutdown diagnostic only, not a 36-joint or G01 PASS. It never
unlocks stand; the normal joints -> stand -> balance -> gait gates remain unchanged.
 
    python3 baekgu/simulation/run_trio_stage2.py close_probe --run "$RUN" --headless
 
Require APP_CLOSE_RETURNED, exit 0, no remaining process group and status PASS.
If the probe fails, preserve the tracebacks and do not repeat the full sweep.
No Ubuntu runtime validation yet. No merge or purchase approval.

## Full extension shutdown verification
Operator close_probe on 8f52f01: PROCESS_EXITED, exit 0, group_remaining false,
wall 6.25 s, physics PASS (probe only), close_returned false, status BLOCKED.
STOP callback workaround eliminated the observed timeout on this probe.
Isaac Sim 5.1 documents fast_shutdown=True by default, which can exit the
process before Python executes the post-close marker. The new teardown sets
/app/fastShutdown=False, checks the runtime setting, and retains skip_cleanup=False.
This is a candidate fix, not a confirmed explanation of the installed binary.
Use a fresh run with the same asset reuse source, test close_probe first.
Only after its execution.json PASS run joints -> stand -> balance -> gait.
No previous evidence promotion; no acceptance threshold changes.
Reference: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.simulation_app/docs/index.html

## Separate development lane after native teardown crash
Operator full close probe at 37739b5: APP_CLOSE_RETURNED, then native segmentation fault,
wrapper exit 1, no residual group, wall 11.01 s, overall BLOCKED. Do not promote.
Explicit --diagnostic-fast uses documented Kit fast shutdown with skip_cleanup=False,
preserves the STOP callback workaround, and records diagnostic_status separately.
It requires completed physics, pre-close success marker, fast-policy marker,
exit 0, no residual group, matching summary hash/identity, and all existing
stage gates (36 joints, ten 30 s stands, four balance cases, crawl).
Formal status remains BLOCKED even when diagnostic_status=PASS; full cleanup,
full G01 and purchase approval remain unverified. Never mix full and diagnostic
evidence. A failed stage stops the sequence. No old physics record promotion.
Use a fresh run and verified asset reuse; default control variant unchanged.
For a separate solver experiment select --variant solver consistently on all
four stages; 8/2 solver iterations, not a validated improvement.
 
    python3 baekgu/simulation/run_trio_stage2.py joints --run "$RUN" --headless --diagnostic-fast
    python3 baekgu/simulation/run_trio_stage2.py stand --run "$RUN" --trials 10 --headless --diagnostic-fast
    python3 baekgu/simulation/run_trio_stage2.py balance --run "$RUN" --headless --diagnostic-fast
    python3 baekgu/simulation/run_trio_stage2.py gait --run "$RUN" --diagnostic-fast
 
These commands are sequential only if each previous command exits 0.
Full native teardown is a separate unresolved blocker. No SDK modification or merge.

## Original controller reproduction (no reinforcement learning)
Original GUI source blob 62ef3d5332f1d33b4327a711d443101bf6fb816b is pinned.
original_yertle_gait.py extracts reviewed original gaitCalc, writeBodyTranslationTick,
calcIk, calcAllIk, updateBodyVals, SetServosSimulation and clamp, without importing
the original GUI or starting serial/UDP threads. The adapter substitutes no-op
hardware interfaces and captures the original target values by joint name.
Neutral targets approximately shoulder -1°, thigh +55°, shin -109° conflict
with the current thigh -90..20° and shin 13..90° joint constraints (8/12).
Upstream commit 125c3f2e85579c54a2693d1c6c5f48b1051d611a changed continuous
joints to revolute with firmware limits. This is a concrete incompatibility
for the older controller, not proof of the cause of failed PPO training.
replay_legacy_yertle.py reverses only that joint-type/limit edit in new colored
URDF copies, leaves mesh bytes unchanged, and uses historical GUI force=35,
gravity=-50, nominal 240 Hz physics and 15 ms control. Initial neutral pose
and one-second settling are explicit adapter choices; GUI input is replaced
with scripted forward command. PID uses the shipped proportional gains.
The optional slow profile changes stride and timing only. This is not
the original GUI verbatim, hardware-valid physics, or formal qualification.
No changes to CAD/STL/current URDF, original GUI, firmware, PR #1, or trained policies.
Do not reuse the legacy models for procurement or capped Isaac Sim certification.
Isaac integration must resolve sign/coordinate conventions against firmware,
geometry and current limits; no blind sign flip or limit loosening is accepted.
CI checks source reuse and runs a three-second PyBullet DIRECT smoke test
without asserting locomotion success. Ubuntu GUI/physical results remain required.
