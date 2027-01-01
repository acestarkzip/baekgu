# Quadruped swarm-control experiments

[한국어](README.md) · **English**


> **2027-01-01 · Planar simulation**: at the same safety margin, two robots meeting head-on passed in 50/50 trials, up from 2/50. Random layouts did not improve. Crossings with walking robots and hardware remain untested.

## What is the goal?

Each robot selects a velocity from local observations of its neighbors using [C++ and ROS 2](../../robot/swarm_ros2/README.md). The planar crossing tests and the walking formation trials are separate experiments.

## Evidence

| Experiment | Observed result | Evidence and limits |
|---|---|---|
| Distributed C++ crossing controller | Against the original CBF at the same 2 cm margin: head-on with 2 robots 2 → 50, circle swap with 6 robots 9 → 49, random with 10 robots 39 → 36 (50 trials each). Only 4/50 four-way trials succeeded with delay, loss, slow motion and noise combined. | [Equal-margin comparison](equal_margin_20270101.md) · [Delay and loss tests](brake_aware_crossing_20261230.md) · [Trial CSV](equal_margin_20270101.csv) · [Controller](../../robot/swarm_ros2/src/brake_aware.cpp). Planar model only. |
| Three-robot formation with MAPPO in Isaac Lab | Three walking robots, 1,024 runs of 30 s: MAPPO succeeds in 853, the hand-written rule in 649 (one training seed) | [Record and code (Korean)](../../isaac_lab/swarm/README.md). The rule is not tuned in Isaac Lab yet, below G08 (90 %), poses are simulator truth plus noise. |
| ROS 2 command isolation | Separate MuJoCo worlds, command to BAEKGU only: BAEKGU moved 0.5091 m, HWANGGU 0 m | [Test record](https://github.com/acestarkzip/baekgu/issues/156#issuecomment-8172869982). Different worlds, so not a collision or formation test. |
| C++ command guard, two robots, bad link | 20 runs per condition: 20/20 up to 200 ms delay or 50 % loss, 4/20 at 80 % loss, sits down at 400 ms delay | [Record and code (Korean)](../../robot/ros2/README.md). Separate MuJoCo worlds: no formation or collision test, and not a real Wi-Fi test. |
| Shared-world following | Position messages stopped in one MuJoCo world: the follower changed to stop, no contact between robots. One 18 s smoke run | [Result and code PR](https://github.com/acestarkzip/baekgu/pull/157). Straight-line test with the simulator's true positions, not sensor-based estimation. |
| Simulated navigation | Drive to goals with ROS 2, SLAM and Nav2 | [SLAM/Nav2 record](../ros2-nav/README.en.md). One virtual robot with the crawl gait, not validated on hardware. |

**Code status:** the Isaac Lab formation code is on main in [isaac_lab/swarm](../../isaac_lab/swarm/README.md); shared-world ROS 2 following is in [draft PR #157](https://github.com/acestarkzip/baekgu/pull/157), not yet merged into main. An earlier version passed an Ubuntu integration smoke; the updated clock-watchdog version still needs an Ubuntu integration run. See [issue #156](https://github.com/acestarkzip/baekgu/issues/156) for conditions and updates.

## Next checks

- Evaluate a stopped leader position and a stopped simulation clock separately; record the stop command and the actual virtual motion.
- Validate odometry, SLAM or relative-sensor localization with common time and coordinate frames.
- Evaluate formation error, distance between robot shapes, contacts and message loss over several start distances and repetitions.
- Connect Isaac Sim's virtual sensors and ROS 2, and compare with MuJoCo under stated conditions.
- Real parts, servos, sensors, power and safety need separate hardware validation.

Targets and gate status follow [G08 in the verification ledger](../../docs/VERIFICATION.md). One successful run is not a pass for swarm operation or hardware safety.

**Use:** find the multi-robot control evidence and its limitations.
