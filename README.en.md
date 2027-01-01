<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/media/baekgu-logo-dark.svg">
    <img src="docs/media/baekgu-logo-light.svg" alt="BAEKGU" width="224">
  </picture>
</p>

<h1 align="center">BAEKGU · Quadruped swarm control</h1>

<p align="center">
  Building a quadruped and a distributed C++ controller that lets each robot decide when to yield.
</p>

<p align="center">
  <a href="README.md">한국어</a> ·
  <a href="#distributed-control">Control</a> ·
  <a href="#baekgu-unit-1">Unit 1</a> ·
  <a href="#quick-links">Demos</a> ·
  <a href="#folders">Code</a>
</p>

<p align="center">
  <a href="experiments/yertle-c018-weight/README.md"><img src="experiments/yertle-c018-weight/model.webp" width="50%" alt="BAEKGU Unit 1 in MuJoCo with a test mass on its back"></a>
  <a href="experiments/servo-arrival/README.md"><img src="experiments/servo-arrival/media/2026-12-22_11_two_boards_12_servos.jpg" width="46.4%" alt="Twelve physical servos wired to two bus adapters"></a><br>
  <sub>Unit 1 in MuJoCo &nbsp; · &nbsp; 12 physical servos before assembly</sub>
</p>

- **[Three-robot crossings, 0/40 → 40/40](experiments/swarm-control/brake_aware_crossing_20261230.md)** · Braking prediction kept the simulated disks apart.
- **[Command loss, 180/180 trials](robot/ros2/README.md)** · In ROS 2 and MuJoCo, commanded velocity reached zero within 0.52 s of the last input.
- **[Zero falls in 50,000 environments](experiments/unit1-isaac-0101/README.md)** · Each independent Isaac Lab world ran one 2.9 kg robot for a 14 s slow walk.

## Distributed control

**When should three robots slow down to let each other cross?** Each robot runs its own [ROS 2 node](robot/swarm_ros2/src/swarm_node.cpp). It chooses a velocity using its goal and its neighbors’ positions and velocities.

The original control barrier function (CBF) controller sometimes requested sharper braking than the [command guard](robot/ros2/baekgu_safety/src/command_guard.cpp) allowed. Adding 5 cm of clearance eliminated distance violations, but 17 trials timed out. The new controller **predicts how each robot would brake to a stop** and has all three yield to the right.

<p align="center">
  <a href="experiments/swarm-control/brake_aware_crossing_20261230.csv"><img src="docs/media/crossing-results.en.svg" width="800" alt="Of 40 matched trials, baseline CBF breached the distance threshold 40 times. Adding 5 cm gave 23 successes and 17 timeouts. Braking prediction passed all 40."></a>
</p>

Each column uses the same starting conditions across controllers. All three simulated disks had to reach their goals **within 30 seconds** and stay **at least 0.60 m apart**, center to center. Minimum separation increased from 0.5994 m with the original CBF to 0.6698 m with braking prediction.

**Open problem** · With delay, packet loss, position noise and slower motion combined, only 4 of 50 four-way crossings succeeded. The next steps are to resolve right of way and test the controller with three walking quadrupeds in simulation.

[C++ controller](robot/swarm_ros2/src/brake_aware.cpp) · [Failure analysis](experiments/swarm-control/cbf_guard_crossing_20261230.md) · [Trial data](experiments/swarm-control/brake_aware_crossing_20261230.csv) · [Reproduction commands](experiments/swarm-control/brake_aware_crossing_20261230.md#재현)

## BAEKGU Unit 1

**Unit 1 is the current 12-joint prototype, still awaiting assembly.** It keeps the leg proportions of the open-source Yertle design with new mounts for STS3215-C018 smart servos. A [dedicated Python module](robot/deploy/unit1.py) defines joint zeros, knee linkage geometry, gait and protection settings.

| Test | Findings |
|---|---|
| [Servo bench](experiments/servo-arrival/README.md) | All 12 servos responded and moved through ±10° without load. Load, heat and physical stopping after link loss remain untested. |
| [MuJoCo](experiments/unit1-runtime-0101/README.md) | With the Unit 1 code at 2.6 kg, all 60 runs ended in a seated stop after walking and turning. At 2.9 kg, 5 of 60 runs triggered a protective stop before sitting. |
| [Isaac Lab](experiments/unit1-isaac-0101/README.md) | Across 50,000 environments at 2.9 kg, peak estimated servo RMS load reached 98.85% of the reference torque. With different seeds, 1 of 8,192 environments exceeded 100%. |

These results support a **2.6 kg total mass target** for the build. Next comes a [fit check with four printed parts](hardware/yertle_c018/README.md#먼저-할-일). Physical walking and load capacity remain unverified.

[Design and assembly](hardware/yertle_c018/README.md) · [Print settings](hardware/yertle_c018/prints.csv) · [Unit 1 URDF](simulation/yertle_c018/baekgu_yertle_c018.urdf) · [Servo tools](robot/sts_bus/README.md) · [Design comparison](docs/DESIGN_COMPARISON.md)

> **Legacy models** · Use [D2](hardware/d2/README.md) to reproduce earlier experiments. Keep its parts and calibration files separate. Policy #6 from the [earlier model](simulation/baekgu.urdf) needs adaptation because Unit 1 uses different joint zeros and signs.

## Quick links

[Experiment index](docs/EXPERIMENTS.en.md) · [Verification ledger](docs/VERIFICATION.md) · [Reproduction guide](docs/REPRODUCIBILITY.md) · [Roadmap](docs/QUAD-SWARM.md) · [Changelog](CHANGELOG.md)

<details>
<summary><strong>Earlier model demos</strong> · Phone control and policy transfer from Isaac Lab to MuJoCo</summary>

Both recordings show simulations of the earlier model.

<p align="center">
  <img src="robot/deploy/phone/media/sim_teleop_2026-12-22.gif" width="560" alt="Controlling an earlier BAEKGU model in Isaac Lab with a phone joystick"><br>
  <a href="robot/deploy/README.md">Phone control</a>
</p>

<p align="center">
  <img src="docs/media/baekgu-mujoco-policy6.webp" width="560" alt="Policy 6 trained in Isaac Lab walking in MuJoCo"><br>
  <a href="mujoco_sim/README.md">Gait comparison across simulators</a>
</p>

[Reference model](docs/media/baekgu-white.webp) · [Color variants](docs/media/baekgu-trio.webp) · [Trot experiments](experiments/gait-c018/README.md)

</details>

<details>
<summary><strong>More experiments and field notes</strong> · Locomotion, formation control, navigation and legacy D2</summary>

- [Three walking robots in formation](isaac_lab/swarm/README.md) · [Two-robot following and communication](experiments/swarm-control/README.en.md) · [SLAM and Nav2](experiments/ros2-nav/README.en.md)
- [Slow gait](experiments/low-speed-gait/README.md) · [Servo comparison](experiments/servo-c018/README.md) · [D2 motion tests](experiments/d2-preprint/README.en.md) · [D2 scaling](experiments/d2-capacity/README.en.md)
- Build log · [Servo selection](https://www.sssrobotics.com/archive/baekgu-c018-servo-gait-physics/) · [Phone control](https://www.sssrobotics.com/archive/baekgu-real-robot-policy-phone-teleop/) · [Servos on the bench](https://www.sssrobotics.com/archive/baekgu-servo-arrival-rotor-inertia/) · [Moving to MuJoCo](https://www.sssrobotics.com/archive/baekgu-rotor-inertia-policy-mujoco-sim2sim/)

</details>

<details>
<summary><strong>Setup and next steps</strong> · Reproduction and hardware validation</summary>

- [Ubuntu](docs/UBUNTU.en.md) · [AWS](docs/CLOUD_ENVIRONMENT.md) · [Development machines](docs/DEVELOPMENT_MACHINES.md) · [Workflow](docs/WORKFLOW.md)
- Through January 25, 2027, the priorities are distributed C++ ROS 2 control and communication fault tests. Physical walking is on hold.
- Open hardware tasks include investigating unusual sounds from four servos, checking fit and strength, and selecting the IMU, computer, power system and emergency stop. Load, thermal and link-loss tests on hardware require separate approval.

</details>

## Folders

| Directory | Contents |
|---|---|
| [robot/](robot/) | [C++ ROS 2 control](robot/swarm_ros2/README.md) · [Command guard](robot/ros2/README.md) · [Gait and phone control](robot/deploy/README.md) |
| [hardware/](hardware/README.en.md) · [simulation/](simulation/README.en.md) | Mechanical design, printable parts and robot models |
| [isaac_lab/](isaac_lab/README.en.md) · [mujoco_sim/](mujoco_sim/README.md) | Parallel GPU evaluation, PyTorch training and cross-simulator comparisons |
| [experiments/](experiments/README.md) · [docs/](docs/) | Test records, [requirements](docs/REQUIREMENTS.md) and reproduction guides |
| [yertle/](yertle/README.en.md) | Upstream CAD, firmware, training code and paper |

The [Korean README](README.md) is the primary version. Some detailed reports are available only in Korean.

## Attribution

BAEKGU is an independent SSS Robotics project derived from [Yertle](https://github.com/Jerome-Graves/yertle). Original work © 2022 Jerome Alexander Graves · [MIT license](LICENSE) · [Credits and rights](NOTICE.en.md) · [Changes from Yertle](docs/YERTLE_VS_BAEKGU.md)

**Use case** · Compare clearance and arrival times at the same intersection, then reproduce how velocity commands change when communication stops.
