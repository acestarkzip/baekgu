# Changelog

**English** | [한국어](CHANGELOG.ko.md)

Changes merged into main; the Korean page is the main one. Entries are grouped by date, newest first. Each day's summary comes before its detailed changes.

## 2027-01-02 daily summary

- Added a [comparison with the published ORCA algorithm, Korean](experiments/swarm-control/orca_comparison_20270102.md) and fixed the controller for bodies slower than their command: four-way crossings under combined disturbances 102 → 1,000 of 1,000. Over seven layouts and four conditions the success rate is similar to ORCA, with 6 distance breaches against 0. Added code that connects three walking robots in Isaac Lab to the C++ controller; the Isaac Lab run itself is NOT_RUN.
- Documented steering correction, one-second loads by mass and the deferred 50,000-environment run in [44 evening trials](experiments/eve-0102/README.md).
- Added [38 Unit 1 daytime trials](experiments/day-0102/README.md) and pre-print checks. Smaller simulated zero offsets improved forward progress but lateral drift persisted.
- Added to the [README](README.en.md): an [animation of six robots swapping places in the planar simulation, Korean](experiments/swarm-control/equal_margin_20270101.md#움직이는-그림), the debugging of a permanent stop caused by one odd message, and commands to run the comparison. The zero-fall result is now labeled as forward walking only, next to the falls seen when walking backward and turning. Legacy notes moved down. `scenario_eval` gained an optional path output; its results are unchanged.
- Added an [overnight snapshot](experiments/night-0102/README.md) with Unit 1 endurance exceptions, fit-check parts and planar crossing results.
- Replaced the README headline "three-robot crossings, 0/40 → 40/40" with a [comparison at the same safety margin, Korean](experiments/swarm-control/equal_margin_20270101.md). The CBF failures were shortfalls of at most 0.6 mm, and a 1 mm margin already gives 40/40. At 2 cm: head-on with 2 robots 2 → 50, circle swap with 6 robots 9 → 49, random with 10 robots 39 → 36 (50 trials each, planar model).
- Added the mean distance of 24 cm to the 50,000-environment Unit 1 result. Corrected the [swarm guide](robot/swarm_ros2/README.md) and [requirements](docs/REQUIREMENTS.md), which still listed completed swarm tests as NOT_RUN or not implemented, and explained how to read NOT_RUN in the [verification ledger](docs/VERIFICATION.md).

## 2027-01-01 daily summary

- Reorganized the [README](README.en.md) around distributed control and BAEKGU Unit 1. Charted 40 matched trials across three controllers and separated simulation results from servo bench measurements.
- Added a [design comparison, Korean](docs/DESIGN_COMPARISON.md) of the original Yertle, legacy D2 and BAEKGU Unit 1, and made Unit 1 the default design ([AGENTS.md](AGENTS.md)).
- Added the [robot-side configuration for BAEKGU Unit 1](experiments/unit1-runtime-0101/README.md). The zero pose, knee conversion and joint ranges were still those of the D2 leg; the default torque limit is now 40 %. 60/60 demos at 2.6 kg (MuJoCo, no hardware). Laid the closed nose STL flat for printing.
- Standardized the display name **BAEKGU Unit 1** across design and experiment guides. File paths and models are unchanged.
- Separated BAEKGU Unit 1 build files and results from legacy D2 and upstream Yertle, and corrected the mass description.
- Added [additional seeds](experiments/unit1-isaac-0101/README.md) and peak joint attribution. One of 8,192 environments exceeded the RMS reference at 2.9 kg.
- Recorded the [unit 1 Isaac Lab evaluation](experiments/unit1-isaac-0101/README.md) with 50,000 environments at 2.9 kg, the 3 kg failure analysis and the overnight plan. Added seed 19 to the D2 baseline.
- Added the [unit 1 weight test](experiments/yertle-c018-weight/README.md) with the original-ratio [design](hardware/yertle_c018/README.md) and [URDF](simulation/yertle_c018/README.md). In MuJoCo it walked 30/30 times up to 3.0 kg and first fell at 3.25 kg. That initial study covered MuJoCo only.
- Recorded [D2 preprint results](experiments/d2-preprint/README.en.md) for 50,000 environments on seed 17, the VRAM guard stop, joint range checks and 22 STL files.
- Added [D2 parallel evaluation](experiments/d2-capacity/README.en.md) with repeated 43,000-environment runs on one GPU, the 40,000 selection, guard stops and servo load recalculation.

## 2026-12-30 daily summary

- Recorded the [startup check](robot/sts_bus/README.md) on 12 servos with torque disabled and added write counts to the log. Walking on hardware remains untested.

- Added [opt-in GPU experiments](isaac_lab/swarm/RISK.md) from 16:00 to 22:00 KST for the requested day only. Daytime and overnight schedules remain automatic.

- Added the [MuJoCo behavior cloning experiment](mujoco_sim/imitation/README.md). Both the expert and the clone fell short of the closed-loop criteria.

- Documented [research priorities for the loaned GPU](AGENTS.md) and how to preserve and reproduce results before returning it.

- Updated the Korean and English [READMEs](README.en.md) and the [swarm index](experiments/swarm-control/README.en.md) with results, limitations and reproduction links for crossings, formation and command loss.

- Extended [GPU scaling pilots](isaac_lab/swarm/RISK.md) from 512 to at most 4,096 worlds. Measured 4.479 effective worlds/s at 512. Larger sizes remain unverified.

- Added [scheduled day/night fall-warning training](isaac_lab/swarm/RISK.md) for three simulated robots. Seven CPU tests passed. Isaac Lab GPU and hardware runs remain unverified.

- **Three-robot crossing fixed with acceleration-aware avoidance (kinematic disk simulation)**: on the same 40 trials, distance violations fall from 40 to 0 and successes rise from 0 to 40 (23 for the 0.05 m margin candidate). The ROS 2 node test passes. One neighbour message with an odd time stamp no longer stops a robot for good. Slow robots still block each other at a four-way crossing; Isaac Sim and hardware are NOT_RUN. [Record (Korean)](experiments/swarm-control/brake_aware_crossing_20261230.md).

- **C++ swarm / guard crossing check (kinematic disk simulation)**: the existing CBF violated the disk separation threshold in 20/20 trials; a 0.05 m margin candidate had no disk overlaps but 9 timeouts. A counterexample also shows the guard can break a feasible CBF constraint. Hardware is NOT_RUN. [Record (Korean)](experiments/swarm-control/cbf_guard_crossing_20261230.md).

- **Swarm controller and C++ command guard integration (kinematic simulation)**: route each robot's timestamped request through its guard; add synthetic IMU and three-robot / communication-loss integration tests. One CI run reached zero output in 0.319 s after the odometry-loss acknowledgment. Isaac Sim and hardware are NOT_RUN. [Details (Korean)](robot/swarm_ros2/README.md).

- **C++ ROS 2 distributed swarm prototype (simple simulation)**: per-robot nodes use a CBF distance constraint and stop on missing or stale neighbor state. A three-robot kinematic launch and Jazzy tests are included. Isaac Sim walking and hardware are NOT_RUN. [Details](robot/swarm_ros2/README.md).

## 2026-12-29 daily summary

- **C++ ROS 2 command guard and a bad-link test with two robots (simulation, hardware NOT_RUN)**: the command and stop rules of the Python safety code, now in C++, give equal results over 252,500 steps. Two simulated robots with separate namespaces and TF frames pass 20/20 up to 200 ms delay or 50 % loss, 4/20 at 80 % loss, and sit down instead of walking at 400 ms delay. Judged from rosbag recordings. The servo rules stay in Python. Evidence: [robot/ros2 (Korean)](robot/ros2/README.md).
- **Servo wording corrected**: the STS3215-C018 is made by Feetech in China and bought in Korea, so "domestic servo" now reads "sourced in Korea". Numbers and conclusions unchanged.
- **Korean first in the documents**: nine pages that opened in English from Korean links, and the mixed-language front page, hardware, swarm, Ubuntu and attribution pages, are now Korean; English moved to `*.en.md`. Numbers and gate states unchanged ([PR 163](https://github.com/acestarkzip/baekgu/pull/163)).
- **Entry page for the multi-robot experiments**: [results, limits and code in progress](experiments/swarm-control/README.en.md) in one place, linked from the README ([PR 159](https://github.com/acestarkzip/baekgu/pull/159)).
- **Multi-robot environment for Isaac Lab and a first MAPPO training (simulation)**: the walking policy is frozen and only each robot's velocity command is learned. Three walking robots, 1,024 runs of 30 s: MAPPO succeeds in 853, the hand-written rule in 649; falls 132 against 232. One training seed, and the rule is not tuned in Isaac Lab yet. Holding a fixed pose without a command raises the safe stops after a message loss from 18 to 118 of 128. G08 and hardware NOT_RUN. [Record](isaac_lab/swarm/README.md).
- **Third evaluation seed for the exported #6 and mjlab policy 4 (simulation)**: policy 4 again had fewer falls, but both exceeded the estimated rated load. Fixed missing STS bus module dependencies in the separate evaluation folder; checked completion and CSV rows. No retraining or hardware PASS. [Evidence and cumulative results](mujoco_sim/README.md#8-세-번째-시드로-정책-비교-재검증-2026-12-29).

**In progress (open PRs, not on main; all simulation, no G07, G08 or hardware pass)**

- **Falls, rule tuning and MAPPO/IPPO in the formation task** ([PR 160](https://github.com/acestarkzip/baekgu/pull/160), [PR 161](https://github.com/acestarkzip/baekgu/pull/161)): three walking robots, 1,024 runs each with one evaluation code. Following succeeds in 678 (rule tuned with walking robots), 811 and 839 (MAPPO), 845 and 798 (IPPO). Falls are similar at 159–181. Two training seeds per method, so no ranking.
- **Two robots over ROS 2** ([PR 157](https://github.com/acestarkzip/baekgu/pull/157), [PR 162](https://github.com/acestarkzip/baekgu/pull/162)): HWANGGU follows BAEKGU in one MuJoCo world and stops 0.30 s after the position messages end (earlier commit, one 18 s run, no contact). The integration test of the latest code, with the clock watchdog and joint/gyro pose estimate, is NOT_RUN.
- **First imitation learning trial** ([PR 154](https://github.com/acestarkzip/baekgu/pull/154)): trained on 50 crawl demonstrations. 0 falls in 12 evaluation runs (1 for the demonstrating controller), but strict success is 0/12 for both, so it does not pass. Joints leaving their range is an open problem.

## 2026-12-28 daily summary

- **AWS cloud environment recorded (specification only, no training speed measured)**: `g6e.4xlarge`, NVIDIA L40S with about 45 GiB, Isaac Sim 4.5.0-rc.36, Isaac Lab commit `dca126ac` and the Python package list. [Record (Korean)](docs/CLOUD_ENVIRONMENT.md).
- **Ubuntu laptop environment checked again**: driver 580.196.07, Isaac Lab v2.3.2, PyTorch CUDA 12.8, package list added. The disk is 87 % full with 53 GiB free. [Record (Korean)](docs/DEVELOPMENT_MACHINES.md).
- **Korean wording**: one word for the teacher in teacher-student distillation; numbers and conclusions unchanged ([PR 152](https://github.com/acestarkzip/baekgu/pull/152)).

## 2026-12-27 daily summary

- **mjlab policy 4 also falls less than #6 in Isaac Lab, another physics engine (simulation)**: 9 / 7 against 60 / 60 falls with the servos that fit the logs (6 commands × 64 robots × 10 s, two seeds); with the original servo values both fall 0–1 times. Forward 0.18 of 0.30 m/s (#6 0.20), turning 0.54 of 0.80 rad/s (0.52). Servo load is no better: up to 124 % of rated (123 %). Evidence: [mujoco](mujoco_sim/README.md#7-4차-정책을-isaac-lab에서도-시험-2026-12-27-12-28).
- **Isaac evaluation read the policy input before the test command was set**: after a restart or a new command a checkpoint saw one step of another command, and #6 fell 12 / 11 times instead of 1 / 1. Fixed in `eval_walk_load.py` (`--stale_command` keeps the old order). Fall counts of earlier Isaac evaluations may be too high; they were not repeated. Evidence: same section.
- **mjlab policies 10 and 11, trained with a cost for spread legs, do not beat policy 4 (simulation)**: 15 / 10 and 17 / 9 falls in 192 runs on the measured-fit servos (policy 4: 11 / 24), but 36 / 24 and 28 / 8 in 96 on the original values (1 / 1). They stretch the front legs and load a servo to 142 % / 129 % of its rating (106 %). Policy 4 stays the candidate; the next training waits for a measured servo stiffness. Evidence: [mujoco](mujoco_sim/README.md#6-고친-환경에서-다시-학습-2026-12-27).
- **mjlab policy 8 hardly falls but is not a hardware candidate (simulation)**: 3 / 0 falls in 192 runs on the servos that fit the logs (policy 4: 11 / 24) and faster turning (0.64). It spreads its legs to the hard stops (79 % of the time walking forward) and loads a servo to 140 % of its rating. Policy 9, trained from scratch, has the same problem. Evidence: [mujoco](mujoco_sim/README.md#6-고친-환경에서-다시-학습-2026-12-27).
- **mjlab runs 5–7, trained on the measured servos, all failed to walk (simulation)**: 48 / 27 and 354 / 311 falls in 192 runs (5, 6), or standing still (7, forward 0.00). Cause for run 7: the training lacked the measured acceleration limit, so even policy 4 fell 136 times inside it (0 with the limit), and standing earned more reward than walking. Both are fixed in the new `Baekgu-Velocity-C018-Free-Accel`; its training is NOT_RUN. Policy 4 stays the candidate. Evidence: [mujoco](mujoco_sim/README.md#5-새-다리-범위와-실측-서보-2026-12-27).
- **mjlab policy 4, retrained with the servo delay, falls less than #6 (simulation, hardware NOT_RUN)**: a gait found without the trot reference. With servo values that fit the measured logs 11 / 24 falls in 192 runs (#6: 149 / 148); with the original servo values 1 / 1 in 96 (#6: 7 / 3). Forward speed is similar (0.20–0.22), turning slower (0.45, #6 0.63) and the feet stay low (4–7 mm). Policy 3, with the trot reference, is worse (94 / 11). Evidence: [mujoco](mujoco_sim/README.md#4-mjlab-학습-2026-12-24-12-27).
- **Policy #6 still walks within the joint range of the new front leg v0.3 (simulation, hardware NOT_RUN)**: 4 / 3 falls in 96 runs each (old range 7 / 3), same speeds. The right side and the rear legs are assumed to have the same range. With the servo values that fit the measured no-load logs it falls 149 / 148 times in 192 runs → two mjlab tasks that learn on these servos are ready; their training is NOT_RUN. Evidence: [mujoco](mujoco_sim/README.md#5-새-다리-범위와-실측-서보-2026-12-27).
- **MacBook hardware and Python environment checked again**: M2 Pro (10 CPU cores, 16 GPU cores), 32 GB memory, 261 GiB free on the SSD, macOS 26.7.3. [Record (Korean)](docs/DEVELOPMENT_MACHINES.md).

## 2026-12-26 daily summary

- **First printable left front leg and front shoulder box v0.3 (designed 2026-12-25, CAD calculations only, hardware NOT_RUN)**: link plane position recovered from the original assembly STEP and kept; adapted to three C018 servos and the D2 linkage. The leg mounts on the front shoulder box and has hard stops on all three joints. Calculated crank stress 7.7 MPa (was 18.3); no overlap in 304 leg poses and 160 poses against the body. [Record](hardware/d2/leg_lf/)

## 2026-12-25 daily summary

- **BAEKGU logo and README front page**: walking Jindo dog logo as SVG for light and dark mode, with a reworked foreleg in the final version. Current stage, teleoperation clip and quick links moved to the top.

## 2026-12-24 daily summary

Overnight simulation on the Ubuntu laptop (finished 23:04 KST 12-23, backup made); morning re-evaluation. First features that use what the smart servos report.

- **Retraining with rotor inertia fixed at 0.005 failed (simulation)**: the recipe of #6 with another inertia, to have a policy ready once the C018 inertia is measured on a leg. It falls 345 times even at its own inertia (64 robots × 6 commands × 10 s, restarting after a fall). #6 stays. Evidence: [gait-c018 (Korean)](experiments/gait-c018/README.md).
- **Options for the weak knee crank compared (GPT calculation, printing on hold)**: the printed crank reaches a calculated 18.31 MPa against a 10 MPa target. Two links, other filaments, an aluminium plate and metal inserts were compared without a decision to print. Follows Ace's decision to keep the original Yertle design and change only what C018 needs; continued in the v0.3 design. [Record (Korean)](hardware/d2/README.md).
- **Build log moved to the website**: the build-log material was taken out of the repository; the README links to the articles on www.sssrobotics.com.
- **Printed fit coupons arrived (hardware, by hand)**: on the Bambu A1 / PLA+ coupons the splined servo horn is very tight at 0.10 mm per-side clearance (sits slightly proud) and slides in at 0.20 mm but falls out when turned over; the 0.30 coupon lost all four thin walls (0.4 mm = one nozzle line). The SO-ARM100 Gauge_0 (near-zero clearance) takes the C018 body only when forced and the servo stays stuck. At 0.20 the horn wobbles very slightly and sometimes falls out; the four screw holes line up. Pulling the servo out of the gauge scraped its paint, mostly at the stepped corners. Proposed (not final, midpoint not tested): 0.15 mm horn seat and a 25.0 × 35.3 mm servo frame with corner relief, to be checked with a second coupon. Evidence: [print_I](hardware/d2/print_I/README.md).
- **Repository folders reorganized**: code for the real robot in `robot/`, parts and leg design in `hardware/`, test records in `experiments/`, MuJoCo in `mujoco_sim/`, original Yertle material in `yertle/`. `dev/` and seven README-only folders are gone; their plans are in the long-term roadmap. The MuJoCo model is split into the robot (`baekgu.xml`) and its surroundings (`scene.xml`). Why: the same folder names existed twice (top level and `dev/`) and the front page did not lead to MuJoCo. `isaac_lab/` and `simulation/` stay, because the training scripts and runs use those paths. Gait, safety and servo calculations are unchanged. `dev/...` paths written as text in older entries are the paths of that time.
- **MuJoCo ROS 2, SLAM and Nav2 simulation (RoboStack Jazzy, Linux CPU; hardware NOT_RUN)**: connected the MuJoCo BAEKGU to `/scan`, leg-derived `/odom`, `/imu/data`, `/joint_states`, `/clock` and tf; added slam_toolbox, Nav2, collision_monitor and an automated drive check. The handoff records the crawl gait (0.1 m/s) as `DRIVE_TEST_OK` for seeds 0–2: 9/9 goals reached, 0.1–3.7 cm SLAM position error, stopped 5–6 cm from the wall, `/stop` and `/resume` worked, and zero falls. Policy #6 is NOT_RUN; lidar and IMU values remain unselected assumptions. [Experiment record](experiments/ros2-nav/README.md).
- **C018 servo stiffness measurement tool (fake SDK test only; hardware NOT_RUN)**: added `stiffness.py` to estimate stiffness, inertia, damping and load calibration using known weights. With the fake model, true kp 25 / 176 / 352 returned 25 (25–26) / 160 (134–197) / 426 (284–852); the test also checks torque-off on exit. It validates the method and arithmetic only inside the assumed model. [Procedure and limits](robot/sts_bus/README.md#강성-측정-stiffnesspy-2026-12-24).

- **MuJoCo model, sim-to-sim, servo identification and an mjlab task (CPU simulation, hardware NOT_RUN)**: policy #6, trained in Isaac, walks at the same speed in MuJoCo (forward 0.23, yaw 0.63, 7 falls in 96 runs). At first it fell 124 times because the foot was simplified to a 6 mm ball; it now has the foot shape measured on the mesh. Fitting the servo model to the measured no-load logs cuts the angle error from 2.5 to 0.45° (on six servos not used for the fit). The pair used so far, kp 25 with inertia 0.018, does not match the logs, and with the stiffer pairs that do match, #6 loads the servos at 1.2–2 times their rating. How often it falls depends strongly on the damping (15–35 or 120–212 falls in 48 runs), which the no-load logs do not settle either → next measurement: stiffness and damping under a known weight. Told to stand, #6 keeps stepping in place at the trot clock and slowly turns → in the window the robot now holds a fixed pose when there is no command (drift 3 → 0°/s). Evidence: [mujoco](mujoco_sim/README.md).
- **Two mjlab trainings failed because the servo delay was missing (simulation, hardware NOT_RUN)**: the gait found on its own walks at 0.08 of 0.30 m/s with 1 fall in 96 runs; the one with the trot reference of #6 at 0.13 with 169 falls. #6: 0.23 with 7 falls. Cause: the setting for the 40–60 ms delay gives 0 ms in mjlab up to 1.6.2 on PyPI (confirmed by reproduction). The setting is fixed and `check` now measures the real delay. Retraining is NOT_RUN; #6 stays. Evidence: [mujoco](mujoco_sim/README.md#4-mjlab-학습-2026-12-24-12-27).
- **Body screen and self-protection (offline and browser tests and CPU simulation only, hardware NOT_RUN)**: temperature, voltage and load of the 12 C018 servos on the phone and in a CSV (`body_screen.py`, read only, with `--demo`). Walks slower from 45 °C, sits to rest at 55 °C, notices a jammed joint (`body_state.py`). In simulation 0 false stops in 60 normal walks; stuck joints noticed 1 → 14 of 20. Thresholds are preliminary until the load and thermal tests. Also connected to the Isaac Lab phone teleop (`sim_teleop.py`; offline tests only, Isaac NOT_RUN). Evidence: [deploy](robot/deploy/README.md), [low-speed-gait](experiments/low-speed-gait/README.md).
- **Simulation window run on the Ubuntu laptop, and fixes (simulation and browser tests only, hardware NOT_RUN)**: (a) joystick and all 12 servos on one screen, plus a view-only window `&watch=1`: two open controller pages cut the walk command from 0.10 to 0–0.03 m/s. (b) No more fall after a rest: provisional leg stops and unpowered-servo friction in the model, largest tilt 37° → 1° (24 runs each). **The real robot has no stops yet.** (c) STOP was off the screen with the phone on its side (not fully visible: 14 cases → 0). Pictures: [low-speed-gait](experiments/low-speed-gait/README.md#창으로-직접-보기-crawl_guipy), [deploy](robot/deploy/README.md).
- **Three features a PWM servo cannot offer (offline and browser tests and CPU simulation only, hardware NOT_RUN)**: (a) check before walking: 24 / 24 healthy robots pass, walking is blocked for 24 / 24 slow servos and 24 / 24 swapped connections. It cannot find play in horn or screws. (b) Why did it stop: angle, load and temperature of the last 30 s as graphs. (c) Soft legs: with a 40 % torque limit a blocked leg presses with 9.1 instead of 18.4 N, walking 6 / 6. The push on a wall drops only from 9.5 to 7.5 N and pushing on ended in a tilt stop in 3 of 12 runs, so it is off by default. Evidence: [deploy](robot/deploy/README.md), [low-speed-gait](experiments/low-speed-gait/README.md#점검과-부드러운-다리-확인-servo_features_checkpy).
- **Old readings no longer look fresh**: when one servo does not answer, the SDK's group read returns the previous values of the servos after it. `sync_read()` in `bus_bench.py` now starts from empty every time (fake-SDK test, hardware NOT_RUN).
- **Yertle vs BAEKGU page**: [YERTLE_VS_BAEKGU](docs/YERTLE_VS_BAEKGU.md): what changed, five strengths of the C018, what got worse, order of work.

- **Retrain with rotor inertia fixed at 0.028 failed (simulation)**: it falls more than #6 even at its own inertia (0.028: 209 vs 70; 0.018: 81 vs 12; 0.009: 27 vs 5) and turns at 0.37–0.44 of 0.80. #6 stays. No more retraining on inertia alone; the servo stiffness and inertia are measured first. Evidence: [gait-c018](experiments/gait-c018/README.md).

- **Retrain #8 with randomized rotor inertia failed (simulation)**: armature U(0.003, 0.035) per env plus joint-target clipping in training. Under the same realistic evaluation it falls more than #6 at every inertia (0.018 / 40 rad/s²: 55 vs 12; 0.009: 11 vs 5; 0.028: 341 vs 70) and loads servos more (115–144% vs 75–101%). Two settings changed together, so the cause is not separated; the teacher was not evaluated. #6 stays the candidate; measuring the real C018 inertia after the legs are built is the next lever. Evidence: [gait-c018](experiments/gait-c018/README.md).

- **Policy #6 is sensitive to rotor inertia (simulation)**: re-evaluated with the knee acceleration limit on the servo side of the linkage, 40–60 ms delay and joint-target clipping. At armature 0.009–0.018 kg·m²: 5–12 falls, forward 0.20–0.23, yaw 0.55–0.62, servo load ≤104%. At armature 0: 32–191 falls; at 0.028: 70–81 falls (load up to 170%), mostly walking backward. The real C018 value is unmeasured, so #6 is a candidate only inside that band. The worse 0.018 result versus the previous evaluation is not yet attributed (three settings changed together). Evidence: [gait-c018](experiments/gait-c018/README.md).

- **Policy #6 holds at the measured 40 rad/s²; retrain #7 failed (simulation)**: #6 at armature 0.018 and servo acceleration 40 (the measured trot-tracking value): 5 falls (none forward or backward), forward 0.25, backward -0.15, yaw 0.77, servo load up to 104%, joints inside the leg CAD range; no randomization 0 falls; shoulder-heavy 9 falls; armature 0.028: 24 falls and 163% backward load. Retrain #7 with acceleration 40 in training barely turns (yaw 0.11–0.15 of 0.80), stands nose-down and loads servos more (up to 119–165%), the same pattern as #3–#5. #6 stays the real-robot candidate; acceleration limits are for evaluation, not training. Evidence: [gait-c018](experiments/gait-c018/README.md).

## 2026-12-23 daily summary

Ubuntu simulation work without servos; evening servo bench on the MacBook.

- **Whole-bus test, six servos per board (hardware, unloaded, new `bus_bench.py`)**: sync write + sync read of six servos takes about 2.1 ms (one 35 ms cycle with 3 missed replies in 500 on the front board), so 50 Hz control has ample margin. Six servos trotting together finished on both boards with no stop; total current up to 0.57 A. Lowest voltage readings (10.6 / 11.7 V) were single readings of one servo while the other five read 12.0–12.1 V, i.e. read glitches, so the servo loop must not stop on one voltage reading. Evidence: [servo-arrival](experiments/servo-arrival/README.md).

- **Servo start check (offline tests and first torque-off, no-motion hardware run), crawl controller and supervisor rules (walking hardware NOT_RUN)**: with just one servo at the factory acceleration the crawl fell in 5 of 20 simulated runs, so `baekgu_bus.py prepare` reads 41, 48 and 85 back and refuses to start if any servo differs, and `sts_char.py` refuses to run when register 41 does not take. New policy-free [crawl_gait.py](robot/deploy/crawl_gait.py): 140/140 runs upright over the demo sequence, random joystick, lost phone link and a 40–50 % torque limit. A phone link lost for 10 s now ends in a controlled sit (it used to stand without a time limit). `sts_char.py` also stops at 80 % load held for 1.5 s and logs its settings (`.json`). Evidence: [low-speed-gait](experiments/low-speed-gait/README.md), [deploy](robot/deploy/README.md), [sts_bus](robot/sts_bus/README.md).
- **Policy #6 re-evaluation prepared (Isaac NOT_RUN)**: options to put the knee acceleration limit on the servo side of the linkage (`--link_profile`, `--delay_max`). The reference trot's knee lift drops from 100 to 81 % at the 40 rad/s² measured on the trot and to 58 % at 30.5, so the current evaluation may be kinder than the robot. Off by default. Evidence: [gait-c018](experiments/gait-c018/README.md).
- **Docs and automatic tests**: README bottleneck, headline-number table (now #6), work queue, #6 reproduction steps and the D2 leg decision match the actual state. GitHub Actions runs the offline tests on every PR. No gate status changed.

- **Insurance servo characterisation (hardware, unloaded)**: new 50 Hz targets in `dev/tests/servo-arrival/sysid/`. 0.5 s trot on all 12: knee lift reached 97% (lag 106–108 ms), thigh 92% (60 ms), fitted 38–40 rad/s² and 35 ms delay, identical across servos. Sine sweeps (ID 2, 11): amplitude ratio ≥ 0.93 up to 2 Hz, 0.53 at 3 Hz (±15°), 0.16 at 8 Hz (±5°). Small steps stop 2–4 counts short (deadband). Sim eval conditions (30 rad/s², 20–40 ms) are conservative. Evidence: [servo-arrival](experiments/servo-arrival/README.md).
- **First real start check (2026-12-23 21:29 KST; torque OFF, no motion)**: after power cycling, all 12 read 41 = 0, 85 = 254 and 48 = 1000, so the check refused to start; after `prepare`, all 12 read 41 = 254 and the check allowed start. Register 85 = 254 survived power-off while 41 reset. Exact write counts were NOT_CAPTURED on that run; the tool now prints and saves `writes N`. [Procedure and hardware record](robot/sts_bus/README.md).

- **No-load final check, 12 servos × 5 tracking runs (hardware)**: 60/60 runs consistent (lag 72–74 ms, fitted 43–52 rad/s², delay 40–45 ms), ID 11 now 46 every run, temperature 31–35 °C with 0–1 °C rise, no safety stops. No defect seen without load; loaded/thermal test still NOT_RUN (before the ~2027-01-21 return window ends). Evidence: [servo-arrival](experiments/servo-arrival/README.md).

- **Gait-target tracking on all 12 servos (hardware, unloaded)**: the 0.1 m/s crawl targets at 50 Hz with register 85 = 254 and `--accel 254`. Results split into two groups, not by servo: 8/24 runs fit 46–48 rad/s² with 40–45 ms delay (lag 74 ms), 16/24 fit 8–9 rad/s² (lag 230–280 ms, factory level). With `sts_char.py` reading register 41 back and rewriting up to 3 times, a rerun of all 12 thigh tracks gave 12/12 fast (46–48 rad/s², one 40; lag 74–76 ms), so a dropped write of register 41 was the cause; the robot's servo loop must verify it too. Evidence: [servo-arrival](experiments/servo-arrival/README.md).

- **Retrain #6 with rotor inertia walks at the measured 30 rad/s² (simulation)**: #2 settings plus armature 0.018 kg·m² only. At armature 0.018 and servo acceleration 30: forward falls 2, forward 0.25 of 0.30, yaw 0.71 of 0.80, servo RMS 71–102% rated (#2 under the same inertia: 408 falls). At 0.028: 6 falls, 0.28, but backward load 145% and joint range beyond the leg CAD range. New real-robot candidate pending export/parity; trot kept. Evidence: [gait-c018 README](experiments/gait-c018/README.md).

- **Fastest real servo acceleration measured (hardware, ID 2, unloaded)**: register 85 = 254 alone changed nothing (10° step still 0.105–0.115 s) because the tool sent register 41 = 0, which is not "no limit". With 41 = 254 too: 10° 10–90% 0.087–0.094 s, about 30.5 rad/s², half the ~60 rad/s² pass line (FAIL). Current is tiny, so the limit is the servo's internal profile, not motor strength. `sts_char.py --accel` help corrected. Evidence: [servo-arrival](experiments/servo-arrival/README.md).

- **Rotor inertia breaks policy #2 (simulation)**: new eval option `--armature`; with 0.018–0.028 kg·m² (C018 unmeasured) #2 falls 408–610 times going forward even with no acceleration limit (forward 0.12–0.15 of 0.30). All training so far had zero rotor inertia. #2 is no longer a real-robot candidate; retraining with `apply_armature.py` (0.018). Evidence: [gait-c018 README](experiments/gait-c018/README.md).
- **Fine-tune from #2 under tightening servo acceleration failed (simulation)**: stages 60 and 45 rad/s² removed falls but slowed walking (forward 0.16 at 60 and 0.11 at 45, cmd 0.30; #2 unchanged: 0.29 with 4 falls / 0.26 with 26 falls). Same outcome as #3–#5; stage 30 and distillation stopped. Trained with the pre-PR 92 servo model. Evidence: [gait-c018 README](experiments/gait-c018/README.md).
- **Low-speed crawl reference check (CPU simulation, no policy)**: a 0.1 m/s gait that lifts one foot at a time stays upright open loop at the measured 19.5 rad/s² (30/30 with ±0.03 rad zero error, servo load 66–76%, inside the leg CAD joint range; the first figures were invalid because of the servo-profile bug and left that range, corrected with re-tuned gait settings); the open-loop trot falls every time. It falls at 0.15 m/s. The 0.5 s trot fails by lag, not lift height; register 85 = 254 extrapolates to 26–29 rad/s²; the simulation has no rotor inertia. Evidence: [low-speed-gait](experiments/low-speed-gait/README.md).
- **Docs refresh**: README bottleneck, EXPERIMENTS, VERIFICATION (gaps between G03/G06 and the current evaluation), REPRODUCIBILITY (patch order up to policy #2, `linkage_D2.csv` missing from Git), WORKFLOW and the `dev/` READMEs now match the records instead of old NOT_RUN / planned wording. Evaluation legend fixed: falls are a count of events, not environments. No gate status changed.
- **Diagnosis: the real servos are too slow for the current gait (simulation)**: the #5 teacher itself does not walk (not a distillation problem); the simulated servo responds like the hardware (10° step 0.110 s vs 0.107 s at 19.5 rad/s²); walking policy #2 collapses below ~45 rad/s² (falls 271 at 19.5, 26 at 45, 4 at 60). Hardware pass line set at ~60 rad/s²; register 85 = 254 to be measured tonight. Leg CAD design range from #2: thigh -0.05 to +0.70, knee -1.20 to -0.30 rad.
- **Slow-gait retrain #5 failed (simulation)**: trot slowed to 0.8 s and knee lift 0.30 rad so the needed acceleration (~18.5 rad/s²) fits 19.5; still barely walks (forward 0.05–0.06, yaw 0.17–0.19, falls 0, PARITY_OK). So acceleration alone does not explain #3–#5; cause unconfirmed, diagnosis next. Joint range now printed by the eval: thigh +0.07 to +0.59, knee -0.84 to -0.39 rad.
- **Measured-servo retrain #4 failed (simulation)**: acceleration 19.5 rad/s² (register 85 = 150) still barely walks (forward 0.06–0.07 of 0.30, yaw 0.14–0.17 of 0.80, trot% 12–34, falls 0, PARITY_OK). The 0.5 s / 0.4 rad trot reference needs about 63 rad/s². #2 stays the real-robot candidate. Evidence: [gait-c018 README](experiments/gait-c018/README.md).
- **Requirements status refresh**: docs/REQUIREMENTS.md implementation table (written 2026-12-17, source presence only) now has a 2026-12-23 column with what was actually done and links; simulation results are not hardware PASS.
- **First print order and spend ledger**: coupons + Gauge_0 ordered from a Kmong print seller (25,600 KRW incl. shipping, arriving 12-24 to 12-25; Bambu Lab, asked to use the same A1/A2L machine that will print the leg parts; same-printer reorder confirmed). New spend ledger in [hardware README](hardware/README.md): running total 675,600 KRW including shipping.
- **Measured-servo retrain #3 failed (simulation)**: with the factory acceleration 8.7 rad/s² the policy does not fall but does not walk (forward about 0, trot% 6–25). Hypothesis: the trot foot lift needs about 63 rad/s², seven times the factory limit; the real robot likely needs register 85 raised too. #2 stays the real-robot candidate. Evidence: [gait-c018 README](experiments/gait-c018/README.md).
- **README repeated disclaimers trimmed**: one simulation notice at the top and shorter image captions. Roadmap scope labels, NOT_RUN items and the servo-load limit are kept. The bottleneck now reflects retrains #3 and #4.
- **README first screen**: goal, roadmap checklist, current bottleneck and out-of-scope items moved to the top. Servo status now matches the physical records (communication and no-load moves done; communication-loss stop, load and thermal tests NOT_RUN). No gate status changed.
- **First print package (CAD by GPT)**: three C018 horn-fit coupons and the SO-ARM100 Gauge_0 servo-body gauge. The seller has no technical data, so the design uses the manufacturer spec and the public SO-ARM100 STEP. After Claude's review the floor went from 1.6 to 3.0 mm (M3×6 screw protrudes 0.5 mm) and clearance labels were added. No calipers: printed coupons set the tolerance. Output-shaft position (10.2 vs 12.5 mm from the case end) is still open. Evidence: [print_I](hardware/d2/print_I/README.md).
- **Corrected-stance retrain #2 done (simulation)**: student `09-10-18` stands in the designed stance (thigh about +20°, knee about -30°). Falls: randomization on 5 / off 1 / shoulder 133 g 2 (straight-legged student 23 / 1 / 4). Backward -0.17 to -0.19 (cmd -0.20), yaw 0.73 (0.80). Servo load stop 90–122%, moving 110–129%, higher than straight-legged. Export PARITY_OK. Real-robot candidate replaced by this student. Evidence: [gait-c018 README](experiments/gait-c018/README.md).
- **Measured servo response in the servo model (PR #67)**: delay 20–40 ms, acceleration 8.7 rad/s² (register 85 factory 50, Ace's choice) ±15%, top speed 5.0 rad/s. Offline test matches the unloaded hardware peak speed (1.22 vs 1.23 rad/s). Retraining with this next.
- **Safe stop and training-model fixes (offline tests, CPU simulation)**: the supervisor gained a controlled sit-down stop (SIT); voltage must now be out of range for 0.5 s and load for 1.5 s (one voltage reading cut torque, and the 2 s load rule tripped after 0.38 s). Stopping while walking with no leg stops, an immediate cut turned the simulated robot over in 5 of 12 runs, SIT in none. Knee readings no longer raise at the linkage-table edge. The servo acceleration model exceeded its limit up to 30x on moving targets; fixed. New patch narrows the joint target clip to the leg CAD working range (Isaac re-evaluation NOT_RUN). Evidence: [deploy](robot/deploy/README.md), [gait-c018](experiments/gait-c018/README.md). No hardware run, no gate status changed.
- **Phone STOP button fix (offline and browser tests only)**: the phone part of PR #91, ported onto the sit-down stop. STOP from a phone with a slow clock is always applied, no page reload is needed after a clear, a second press still cuts torque at once after a reload, and a joystick held while STOP is cleared is ignored. Evidence: [deploy README](robot/deploy/README.md). No hardware run.
- **Gait-tracking measurement for one servo, prepared (offline tests only)**: the front-left leg targets of the 0.1 m/s crawl are in `bench_target_crawl.csv`, `sts_char.py track` plays and logs them at 50 Hz, and `bench_target.py compare` fits the real acceleration limit and delay. Model prediction: about 130 ms lag at 19.5 rad/s², 68 ms at 39. An independent recheck of the crawl holds (forward 30/30, backward 29/30). Evidence: [low-speed-gait](experiments/low-speed-gait/README.md). Hardware NOT_RUN.

## 2026-12-22 daily summary

Results before the servos arrived in the evening are simulation/offline. Hardware work so far is servo ID setup only (no motion).

- **Real-robot policy**: the 47-input student excludes base velocity, but the recorded checkpoint used action offset 0 and stood nearly straight-legged. Its metrics are a baseline, not evidence for the designed 0.35/-0.52 rad stance; corrected-stance retraining is still in progress.
- **Robustness training**: delay 0–40 ms, servo strength ±20%, zero offset ±0.03 rad. Under it the earlier policy fell 6,728 times, the robust one once (teacher-level conclusion).
- **Deploy software**: policy export, numpy runtime, joint ↔ servo count mapping through the D2 linkage, zero capture, supervisor, phone page. Phone teleop of BAEKGU in simulation works.
- **Parity PARITY_OK**: the 47-input baseline runtime matched simulator joint targets (6.3e-07 rad); this does not validate the corrected-stance retrain.
- **Key finding (cause confirmed)**: the servo model stored its zero-error randomization in the same variable Isaac Lab uses for the stance offset, so every policy trained since PR #33 stood nearly straight-legged (offset 0) instead of the design stance (thigh 0.35, knee -0.52); stance 4 and earlier are not affected. Fixed (PR #52); a 1-minute check printed OFFSET_OK (zero-action stand thigh +20.5°, knee -31.4°). Corrected-stance retraining started 17:23 KST.
- **Eval tool**: now measures lateral/yaw tracking and mean joint posture (PR #51). The first (still straight-leg) robust teacher tracked lateral ±0.13–0.14 (cmd ±0.15) and yaw 0.68 (cmd 0.80) with 0 falls under randomization.
- **Design (GPT)**: pre-arrival package; the 792-sample sweep and follow-up localized the reference-STEP overlap to the output-shaft boss and original femur seat (PR #47/#48; delivered C018 fit still unverified); shoulder mass/COM estimate converted to the URDF frame.
- **Servo prep**: runbook, measurement sheet, board setting (jumper B), MacBook setup.
- **Servos arrived (hardware)**: 12 received; box labels confirm ST-3215-C018 (nominal 30 kg·cm, 0.222 s/60°, same as the sim model, not measured). IDs 1–12 set on the MacBook, 0 failures. Two-board `check`: all 12 respond, 12.1–12.3 V, 29–31 °C; 60 s `monitor` ran to the end (last two reads: all 12, 31–33 °C) (no motion, no torque). Most sit near the 0°/360° wrap, so centering is needed before assembly. Evidence: [servo arrival record](experiments/servo-arrival/README.md) (PR #55–#66). Unloaded characterization: pure delay ~0.03 s, max-acceleration register 85 (factory 50) limits the response, 85 = 150 gives 10–90 % in 0.107 s, top speed ~5.0 rad/s, all 12 respond alike, all 12 centered at 180°. A ±90° swing dropped the supply to 10.4 V while decelerating (regeneration suspected; a power-design check item).

## 2026-12-22 — action-offset cause found: zero-error variable overwrote the stance offset

- `ServoLimitedTrotAction` stored its ±0.03 rad zero-error randomization in `self._offset`, the same attribute Isaac Lab `JointAction` uses for the stance offset. Every policy trained since commit 3a79cc8 (PR #33) therefore used stance 0 (near straight legs), whatever the config said, and the zero error was added twice. Stance 4, the D2 servo-model retrain and the morning student are not affected.
- The first corrected-stance teacher (`07-01-47`) still stood straight-legged (thigh +1..+14°, knee -18°) for this reason; its other numbers: falls 0 with randomization, servo-side load 83–118%, lateral ±0.13–0.14 (cmd ±0.15), yaw 0.68 (cmd 0.80).
- Fix: rename to `_zero_err`; new 1-minute `check_action_offset.py` must print OFFSET_OK before the next long training run. Runtime check on Ace's laptop: offset 0 / 0.35 / -0.52, zero-action stand thigh +20.5°, knee -31.4°, OFFSET_OK; retraining started 17:20 KST.
- Eval tool now reports lateral/yaw tracking and mean thigh/knee angles (PR #51). Evidence: [gait-c018 README](experiments/gait-c018/README.md).

## 2026-12-22 — gait results-table correction after the action-offset finding (PR #49)

- Updated the [C018 current-results table](experiments/gait-c018/README.md) to flag the near-straight-leg action offset and distinguish the input-correct 47-input student baseline from earlier false student results that used the teacher observation group.
- The recorded 47-input checkpoint `2026-12-22_05-56-13/model_299.pt` and its PARITY_OK result describe the old near-straight-leg setup. They do not demonstrate the designed thigh 0.35 / knee -0.52 rad stance.
- Corrected-stance retraining is still in progress. Replace this baseline after the run is evaluated and rerun parity for the new checkpoint. No physical gait PASS is claimed.

## 2026-12-22 — D2 thigh interference localized to the servo/femur interface (PR #47/#48)

- The 792-sample reference-STEP sweep covered 22 thigh poses from 0.55 to 0.76 rad and 36 servo-body rolls. The overlap stayed about 8.05–8.20 mm³ in all 22 poses.
- Follow-up inspection located the thin-ring overlap near T at approximately (+3.3, 0, +11.9) mm in the original CAD frame: the reference servo's conical output-shaft boss meets the original femur's concentric horn seat/ledge.
- This points to a C018-specific shaft/horn/fastener interface redesign after physical measurement, rather than treating the proxy result as a broad femur-body clearance problem. The proxy is not the delivered C018; its horn fit and the complete D2 motion sweep remain unverified. No clearance or print PASS is claimed.
- Evidence: [clearance review and sweep files](hardware/d2/clearance_H/REVIEW.md).

## 2026-12-22 — supervisor input checks, purchase/gate wording, ignore rules (no hardware run)

- `deploy/supervisor.py`, `sts_bus/safety.py`: NaN, a wrong joint count or stale sensor values now latch STOP (before: stayed RUN); a bad phone command gives STAND (before: NaN became full reverse). `sensor_time` is a new required argument of `Supervisor.step()`. Details in `dev/hardware/deploy/README.md`.
- `docs/VERIFICATION.md`: servo purchase done is now separate from fit/power approval; G04a/G04b stay BLOCKED.
- `.gitignore`: servo logs, calibration CSVs, exported policies/checkpoints. ESP32 WiFi name/password moved from `yertle_lib.cpp` to a git-ignored `wifi_config.h`; the old values were upstream defaults and stay in git history.

## 2026-12-22 — 47-input student baseline and shoulder-heavy mass check (before stance-offset correction)

- Re-distilled from the robust teacher with fixed observation groups: `yertle_flat_distill/2026-12-22_05-56-13/model_299.pt`. Randomized evaluation: 23 falls over 6 commands (12 forward), servo RMS 72% at stop / 93–116% while moving, backward speed -0.12 for a -0.20 command. Nominal: 1 fall. `eval_walk_load.py --shoulder_mass` (133 g per shoulder link, same total mass; GPT estimate): 4 falls, 73% / 88–109%. Later inspection found this checkpoint used action offset 0 and stood nearly straight-legged. Treat it as a pre-correction baseline, not a result for the designed stance; repeat evaluation after stance-offset retraining. Yaw/lateral tracking remains unmeasured.

## 2026-12-22 — fix: distilled "student" was seeing base linear velocity

- Export parity check failed (`policy input 50 != observation 47`). rsl-rl 3.x reads the student observations from the `"policy"` key of `obs_groups`; the inherited `{"student": ...}` key was ignored, so both distilled students used the teacher's observation group (with base linear velocity). Fixed `isaac_lab/rsl_rl_distill_cfg.py` (`{"policy": ["student"], ...}`); `export_policy.py` now refuses a mismatched network and no longer hangs on exit. The student metrics recorded under "robustness training" and the earlier "deployable student policy" entry are not valid as deployable-policy evidence; re-distillation with the corrected observation group is required.

## 2026-12-22 — robustness training (delay, strength, zero offset)

- Servo-model randomization (`apply_robust.py`; eval `--nominal`). Under randomization the morning student fell 6,728 times; the retrained policy fell once with servo load 81–117% of rated. Backward speed was -0.15 for a -0.20 command and trot ratio 63–83%. Later observation-group inspection showed this student used the teacher observation, including base velocity. These figures are not deployment evidence for a sensor-only student; retain the robustness result as teacher-level evidence only. Do not use `yertle_flat_distill/2026-12-22_02-44-43/model_299.pt` as a real-robot candidate.

## 2026-12-22 — phone teleop page (no robot connection)

- `deploy/phone/`: stdlib-only LAN server + one-page phone controller (joystick, turn slider, latched STOP, 50 ms send, release = zero, background = stop sending). Feeds `supervisor.py`. 6 tests + headless phone-emulation check (push up 0.24 m/s, release 0, STOP latched).

## 2026-12-22 — zero capture + walking supervisor (no hardware run)

- `sts_bus/capture_zero.py`: torque-off, read-only zero-jig capture and hand-move sign capture, writes the calibration CSV `servo_map.py` loads (4 tests).
- `deploy/supervisor.py`: RUN / STAND (phone lost, zero command) / latched STOP (servo faults, tilt, tracking error, loop overrun, phone stop), command clamp and rate limit (6 tests). Thresholds preliminary.

## 2026-12-22 — D2 pre-arrival package (GPT)

- `dev/hardware/d2/prearrival_G/`: link mass table frame (servo rows 55 g nominal, link values blank), torque/thermal jig concept, zero jig record, power distribution draft, IMU/computer placement. Review: knee servo owner must match the linkage model (dm/dthigh != 0 implies a non-thigh mount); link masses still needed.

## 2026-12-22 — deploy bridge (no hardware commands)

- `dev/hardware/deploy/`: student policy export (weights, observation layout, parity log), numpy runtime, joint <-> encoder count mapping through the D2 linkage with jig calibration, hardware-free checks. The bridge entry initially recorded real-policy parity as NOT_RUN; PR #41/#42 later recorded PARITY_OK for the 47-input baseline. Physical hardware remains NOT_RUN. The 11 offline tests are documented as passing.

## 2026-12-22 — deployable student policy

- Distilled stance 4 under the D2 servo model with observation noise and an intended student input without base linear velocity (`apply_deploy_student.py`, `eval_walk_load.py --student`). It initially appeared to match the teacher in simulation (falls 0, moving RMS 108–128% of rated). Later inspection found the inherited observation-group key made the student use the teacher input, including base velocity; these figures are invalid as deployable-student evidence.

## 2026-12-22 — rename baekgu/ to dev/, clarify inherited-file rule

- Rename the in-repo `baekgu/` folder to `dev/` (it looked like a nested repository); update every link and script path.
- Clarify per Ace: the separate Yertle fork repository stays untouched; inherited files inside this BAEKGU repository may be improved for BAEKGU with reasons recorded and attribution/MIT license kept (AGENTS.md, REQUIREMENTS, WORKFLOW, README).
- Rewrite `dev/README.md` to list what the folder actually contains.

## 2026-12-22 — D2 physical design requirements (documentation)

- Add `dev/hardware/d2/`: CAD session's mass-properties template (STEP E) and integration requirements with checklist F01–F14 (STEP F), plus notes on matching the simulation model. Requirements only; all physical values pending.

## 2026-12-22 — servo mass correction (documentation)

- C018 weight 89 g (source not verifiable) corrected to nominal 55 g in the servo table and the weight budget (now about 1.6–1.75 kg). Simulation mass (2.15 kg model, 2.3 kg eval) intentionally unchanged until CAD mass properties; actual weight to be measured at arrival.

## 2026-12-22 — servo characterization logger

- Add `dev/hardware/sts_bus/sts_char.py` (one servo: log / speed C1 / step C2 / hold C3-C4, fast block reads to CSV, summaries, torque OFF on exit and safety stops) and fake-SDK tests. Not run on hardware.

## 2026-12-21 — knee linkage STEP D candidates and per-actuator eval output

- Add the CAD session's STEP D package (D1–D5, thigh reaction ratio in the objective) under `dev/tests/gait-c018/linkage/step_d/`. Preliminary, not for print.
- `eval_walk_load.py --csv` writes per model/case/actuator-group (shoulder, thigh, knee) RMS, peak, saturation, speed and current; `summarize_linkage_csv.py` prints one line per mass x model x group.

## 2026-12-21 — knee linkage STEP C candidates for simulation

- Add the CAD session's crank/link optimization package (C1–C4, X1 sweeps, scripts, servo zero definition, calibration template) under `dev/tests/gait-c018/linkage/step_c/`. Preliminary, not for print.
- `eval_walk_load.py --linkage` accepts several CSVs and reports each on the same rollout; poses outside a grid count as stall instead of being extrapolated.

## 2026-12-21 — research evidence and portfolio index (documentation only)

- Replace the stale initialization-only status on the landing page with a dated summary of recorded simulation results, hardware-tool status, and physical validation gaps.
- Add a research evidence index and an experiment-record template; explicitly note historical run metadata that was not captured.
- Label inherited Yertle simulation/ROS 2 demonstrations separately from BAEKGU physical validation and correct the Isaac Lab guide's claim that a generated USD is tracked.
- Surface existing simulation media with captions that identify their scope. No runtime behavior changed and no new experiment was run.

## 2026-12-21 — evaluation of servos sourced in Korea (simulation evidence only)

- Record STS3215-C018 (12V 1:345) selection versus 7.4V variants and alternatives, with spec sources, in dev/tests/servo-c018/.
- Add PyBullet headless and Isaac Lab servo-limit scripts, a bench test script for STS bus servos, and a local-only patch script for C018 Isaac settings.
- Findings: inherited flat task lacks a base-height reward (policy crawled); Isaac Lab 2.3 ignores `velocity_limit` on implicit actuators. Inherited code unchanged. No gate PASS claimed.
- Add walking-load evaluation (eval_walk_load.py) results: inherited policy setup saturates knee torque even when standing, for both original and C018 limits; two penalty variants failed (collapse / no walking). Record purchase list and wiring rules. No gate PASS claimed.

## 2026-12-21 — C018 gait fixes (simulation evidence only)

- Record five local-patch steps in dev/tests/gait-c018/: knees mirrored to point backward (upstream stance had all knees forward, so +x walking looked backward), joint-target clipping, base-height target, alive bonus, torque-cost tuning. Best so far (step 5): forward 0.31 m/s at 0.30 command, falls 0, standing current halved; knee saturation while walking and crouched posture remain.
- Findings: applied_torque_limits penalty blocks stepping with this actuator model; unclipped targets pin knees at stall. Add `--extra_mass` to eval_walk_load.py for weight sweeps.
- Add print-fit pre-check: original parts are SpotMicro standard-servo pockets; STS3215 needs redesigned mounts, shoulders and femur connector; mass budget ~2.0–2.15 kg. Inherited code unchanged. No gate PASS claimed.

## 2026-12-21 — development checkout paths clarified (documentation only)

- Record MacBook `~/projects/baekgu` and Ubuntu `~/baekgu-repo` as separate current checkout paths.
- Update Ubuntu quick start to clone only to its Ubuntu path and stop if that path already exists without Git metadata. No environment installation or runtime behavior changed.

## 2026-12-21 — two-bus STS3215 tool (not run on hardware)

- Add dev/hardware/sts_bus/: ID map (front 1–6, rear 7–12), pure-python safety rules with unit tests (comm loss incl. one bus lost, over-temp, voltage, sustained load), and a read-only setid/check/monitor tool that turns torque off on both buses on any trip. Checked only with a fake SDK. No motion commands; no gate PASS claimed.

## 2026-12-21 — weight test and trot gait prior (simulation evidence only)

- Weight test at ~2.3 kg (step-5 policy): falls 0, forward tracking held; knee saturation and current unchanged from 2.15 kg, so the policy, not mass, is the limit.
- Add trot gait prior (apply_gait_trot.py, gait_prior.py): 0.5 s phase clock observation, diagonal-pair contact reward, swing-foot clearance reward. eval_walk_load.py now reports trot% (diagonal-pair-only contact). Baseline recorded for step 5. No gate PASS claimed.
- Trot steps 1–5 (posture reward, reference-joint tracking, fore-aft foot penalty, residual action around a reference trot) all ended with one leg pair folded or braced; recorded as partial/failed with diagnostics.
- Root cause: inherited PhysX solver iterations 4/0 at 5 ms cannot hold 25 g leg links under a 1.85 kg base; knees collapse past their limits even with zero policy output (stand_test.py). 16/2 iterations (apply_sim_fix.py) or 1 ms stands level. All earlier gait numbers are invalid.
- Retrained on the fixed physics (2.3 kg): falls 0, forward 0.30 m/s tracked, trot% 83, front legs extended, level stand at stop. Torque RMS still 154–227% of rated and stance crouched; next step raises the torque cost (apply_sim_fix2.py). No gate PASS claimed.

## 2026-12-21 — reproducibility checklist (documentation only)

- Add docs/REPRODUCIBILITY.md: what exists and what is missing to reproduce BAEKGU (local sim patches, checkpoints on a rental laptop, videos, seeds, arrival inspection, actuator data, CAD/print settings, wiring), with the exact patch order for the current simulation state.
- Record rsl-rl-lib 3.1.2 in DEVELOPMENT_MACHINES.md; record the 2026-12-21 purchase in dev/hardware/README.md. No gate PASS claimed.

## 2026-12-21 — current results and single source for numbers (documentation only)

- dev/tests/gait-c018/README.md gains a "current results" table at the top; sections measured on the broken PhysX settings (fix 1–5, weight test, trot steps 1–5) are marked invalid and kept as history.
- README, docs/EXPERIMENTS.md, docs/VERIFICATION.md and dev/tests/README.md now link to that table instead of repeating the outdated fix-5 numbers; README image replaced with the post-fix trot screenshot. No gate PASS claimed.
- Torque cost -0.02 on fixed physics (apply_sim_fix2.py), 2.3 kg: torque RMS down 7–19% (stop 125%, forward 210% of rated), falls 0, forward tracked; trot% fell for backward/turn. Trot loads two legs at a time, so about 2x standing knee torque appears physical rather than a reward issue. No gate PASS claimed.
- Stance comparison without training (stand_pose_test.py): straightening the knee so the foot sits midway between hip and knee cuts the largest standing torque from 102% to 60% (thigh 0.35 / shin -0.52) or 30% (0.25 / -0.37) of rated. apply_stance2.py retrains with 0.35 / -0.52 and a 0.24 m height target. No gate PASS claimed.
- Stance 2 retrain (2.3 kg): falls 0, forward 0.31, standing current 4.2 A, forward saturation 8.7%, but forward RMS 230% because the policy keeps its residual at the ±0.25 rad cap and re-bends the rear knees. apply_stance3.py adds a residual (action_l2) penalty. No gate PASS claimed.

## 2026-12-21 — fixed robot colors

- Add simulation/baekgu.urdf (white), hwanggu.urdf (yellow) and heukgu.urdf (black): the Yertle baseline with only the shell color changed; simulation/yertle.urdf stays green. check_fixed_colors.py verifies the one-line difference against generate_colors.py. Reproduction order now starts from baekgu.urdf. Isaac import of the new files: NOT_RUN (same change was rendered white on Ace's Ubuntu via a local edit).
- Stance 3 (residual action_l2 -0.1), 2.3 kg: best so far. Forward RMS 130% of rated (from 230%), saturation 1–3%, mean current 4.5 A, trot% 91–99 for every moving command, backward tracked, feet under hips, level body. Remaining: steps in place at zero command; RMS still above rated. apply_stance4.py raises standing commands to 20%. No gate PASS claimed.
- Stance 4 (standing commands 2% → 20%), 2.3 kg: stands still on four feet at zero command (trot% 0, standing RMS 87% of rated, 3.6 A); forward 0.30 and backward -0.20 tracked exactly; moving RMS 125–148% (joint side). Preliminary CAD linkage analysis (other session): the original knee linkage makes knee-servo torque ~1.2–1.5× the joint torque in the walking range, rising near full extension; not yet verified on hardware. No gate PASS claimed.

## 2026-12-21 — servo-side evaluation and arrival plan (no hardware run)

- eval_walk_load.py `--linkage <csv>` reports thigh and knee torque/speed on the servo side for the body-mounted knee servo (virtual work through the linkage Jacobian). Adds the preliminary original-Yertle linkage table (dev/tests/gait-c018/linkage/).
- Add dev/tests/servo-arrival/: arrival checklist with pass criteria and a characterization plan (speed, step response, static torque, heating, linkage ratio) to replace simulated servo assumptions. All NOT_RUN.

## 2026-12-17 — parallel roadmap revision (documentation only)

- Clarify inherited code versus new planned features, P0/P1/P2, dependencies, hardware/ROS/RL parallel tracks and Mac/Ubuntu roles.
- Define proposed quantitative acceptance gates, safety holds and evidence protocol. No new runtime or hardware PASS claimed.
- Preserve Yertle source/geometry and keep custom head retired. No new release tag or implementation change.

## 2026-12-16 — v0.1 initialization

- Retain Yertle baseline and MIT license; keep original README as README.yertle.md.
- Add bilingual BAEKGU introduction, attribution, Ubuntu setup, verification gates and QUAD-SWARM roadmap.
- Add documentation-only research workspace. No hardware, firmware, ROS or simulation behavior changes. No new BAEKGU release tag created.
