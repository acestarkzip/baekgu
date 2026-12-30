# Quadruped swarm-control experiments

[한국어](README.md) · **English**


> **2026-12-29 · Simulation smoke:** two virtual quadrupeds followed in one MuJoCo world; a leader-position topic was intentionally stopped. This is not a hardware or network-failure validation.

## What is the goal?

BAEKGU prioritizes one physical walking robot while exploring multi-robot coordination in simulation. This page indexes existing evidence and distinguishes it from planned work.

## Evidence

| Experiment | Observed result | Evidence and limits |
|---|---|---|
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
