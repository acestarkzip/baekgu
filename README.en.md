<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/media/baekgu-logo-dark.svg">
    <img src="docs/media/baekgu-logo-light.svg" alt="BAEKGU logo, a walking Jindo dog" width="720">
  </picture>
</p>

<h1 align="center">BAEKGU · Quadruped locomotion and distributed control in C++</h1>

<p align="center">
  <img src="https://img.shields.io/badge/python-3670A0?style=for-the-badge&logo=python&logoColor=ffdd54" alt="Python">
  <img src="https://img.shields.io/badge/PyTorch-%23EE4C2C.svg?style=for-the-badge&logo=pytorch&logoColor=white" alt="PyTorch">
  <img src="https://img.shields.io/badge/NVIDIA%20Isaac%20Lab-%2376B900.svg?style=for-the-badge&logo=nvidia&logoColor=white" alt="NVIDIA Isaac Lab">
  <img src="https://img.shields.io/badge/MuJoCo-%23444c56.svg?style=for-the-badge" alt="MuJoCo">
  <img src="https://img.shields.io/badge/ros%202-%230A0FF9.svg?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2">
</p>

<p align="center">
  <b>Phone control for one simulated quadruped. Local decisions for multiple robots sharing an intersection.</b>
</p>

<p align="center">
  <a href="README.md">한국어</a> ·
  <b>English</b> ·
  <a href="#baekgu-unit-1">BAEKGU Unit 1</a> ·
  <a href="#quick-links">Quick links</a> ·
  <a href="#folders">Folders</a>
</p>

> The Korean page is the main one and is updated first. Pages marked (Korean) have no English version yet.

## BAEKGU Unit 1

**BAEKGU Unit 1** is our first quadruped under development. It keeps Yertle’s leg proportions and uses mounts designed for STS3215-C018 servos.

| Version | Design and model | Use |
|---|---|---|
| **BAEKGU Unit 1 · Current build** | [Design and assembly](hardware/yertle_c018/README.md) · [Print settings](hardware/yertle_c018/prints.csv) · [BAEKGU Unit 1 URDF](simulation/yertle_c018/baekgu_yertle_c018.urdf) | [Isaac Lab crawl](experiments/unit1-isaac-0101/README.md) · [MuJoCo mass study](experiments/yertle-c018-weight/README.md) |
| Legacy D2 | [Previous legs](hardware/d2/README.md) | Compare [six-motion results](experiments/d2-preprint/README.en.md) and earlier fit tests |
| Upstream and earlier simulations | [Original Yertle](yertle/design/README.en.md) · [Earlier BAEKGU URDF](simulation/baekgu.urdf) | Reference and reproduction of earlier policy and swarm experiments |

**Start with the [four fit-check parts](hardware/README.en.md).** Keep D2 parts separate. The [BAEKGU Unit 1 model](simulation/yertle_c018/README.md) changes joint zeros and signs, so policy #6 cannot be used unchanged.

## Selected experiments

**Three simulated robots completed 40/40 crossings, up from 0/40.** With the same starting conditions, all three had to arrive within 30 seconds and stay at least 0.6 m apart, measured center to center.

The original control barrier function (CBF) controller assumed it could brake faster than the safety node allowed. Each robot now predicts its own braking path and its neighbors’ paths, then yields to the right. [C++ implementation](robot/swarm_ros2/src/brake_aware.cpp) · [Failure analysis](experiments/swarm-control/cbf_guard_crossing_20261230.md) · [Reproduce the comparison](experiments/swarm-control/brake_aware_crossing_20261230.md#재현)

| Simulation | Result | Limits |
|---|---|---|
| [Legacy D2 preprint evaluation](experiments/d2-preprint/README.en.md) | **50,000** environments on one GPU, six baseline motions on seeds 17 and 19. [43,000 on three seeds](experiments/d2-capacity/README.en.md). | Independent simulations. Servo overload remains unresolved. |
| [Crossings · planar disks](experiments/swarm-control/brake_aware_crossing_20261230.md) | Minimum center distance of **0.6698 m** with three robots | Only **4/50** four-way trials succeeded with delay, packet loss, position noise and slower motion combined. |
| [Formation · Isaac Lab](isaac_lab/swarm/README.md) | Three walking robots, 30 seconds per trial. MAPPO succeeded in **853/1,024** trials and the rule in **649/1,024**. | One training seed. The rule had yet to be tuned in this environment. |
| [Command loss · ROS 2 and MuJoCo](robot/ros2/README.md) | Velocity commands reached zero within **0.52 s** of the last command in **180/180** trials. | Separate simulated worlds. Physical stopping time is unmeasured. |

> **First prototype in preparation** · [All 12 servos](experiments/servo-arrival/README.md) passed communication and no-load motion checks. Walking on hardware and C++ crossings with three walking robots remain untested. All robot images and footage below are simulations.

<p align="center">
  <img src="robot/deploy/phone/media/sim_teleop_2026-12-22.gif" alt="Phone teleoperation of simulated BAEKGU" width="640"><br>
  <em>Phone teleoperation in simulation (Isaac Lab, 2026-12-22, earlier policy) · <a href="robot/deploy/README.md">Record (Korean)</a></em>
</p>

**BAEKGU Unit 1 configuration**

- 4 legs with 3 joints each
- 12 smart servos (STS3215-C018, 12 V, in hand) that report angle, temperature, load and voltage
- Phone control demonstrated in the earlier simulation
- [BAEKGU Unit 1 URDF](simulation/yertle_c018/README.md) mass estimate of 2.536 kg excluding loose wires. Test masses vary by run.
- Robot-side code for BAEKGU Unit 1 ([simulation record, Korean](experiments/unit1-runtime-0101/README.md))
- Not chosen yet: IMU, control computer, battery, emergency stop

Based on the open-source [Yertle](https://github.com/Jerome-Graves/yertle) platform. Inherited files are adapted for BAEKGU, with attribution and the MIT license kept.

---

BAEKGU is a quadruped robotics research project by SSS Robotics based on Yertle.

## First milestone

Through January 25, 2027, prioritize distributed swarm control in C++ and ROS 2: test simple models, intersections and communication faults, then connect three walking robots in Isaac Sim. Physical walking is paused; servo load, heat and communication-loss stopping tests require user approval.

## What is different from Yertle

BAEKGU aims to be a robot dog that **feels its own body**. Yertle's PWM servos only receive commands; the STS3215-C018 smart servos also report their real angle, temperature, load and voltage. BAEKGU shows this on the phone and slows down or sits to rest when a servo gets hot (simulation and offline tests so far). Unit 1 is the default design; the [design comparison](docs/DESIGN_COMPARISON.md) (Korean) covers the original Yertle, legacy D2 and Unit 1. The [servo and control comparison](docs/YERTLE_VS_BAEKGU.md) (Korean, English summary) also lists what got worse and what is not proven yet.

## Roadmap

Checked items were carried out within the scope in parentheses. Pass/fail is tracked separately in the [verification ledger](docs/VERIFICATION.md).

- [x] Train a walking policy (simulation)
- [x] Distill a deployable student policy and check export parity (simulation)
- [x] Drive BAEKGU from a phone (simulation)
- [x] Set IDs, check communication and run small no-load moves on all 12 servos (physical servos, before assembly)
- [ ] Retrain with measured servo values (simulation)
- [ ] Servo load, thermal and fit tests (physical)
- [ ] Assemble one leg, then the full robot (physical)
- [ ] Supported standing, then low-speed walking, turning and stopping (physical)

**Current bottleneck:** resolving gridlock under degraded communication and testing the crossing controller on three walking robots. On the hardware side, IMU, control computer, battery, fuses and emergency stop are not chosen yet, BAEKGU Unit 1 fit and strength remain unverified, and servo load and thermal tests are NOT_RUN. Earlier models have two recorded gait approaches. These include a policy-free [0.1 m/s crawl](experiments/low-speed-gait/README.md) that stays upright in a simplified simulation with the measured servo response, and [policy #6](experiments/gait-c018/README.md), which walks in Isaac Lab but still has open differences to the robot. Neither has walked on hardware.

**Out of scope for the first milestone:** high-speed running, jumping, voice/VLA and physical swarm operation. Later plans are in the [long-term roadmap](docs/QUAD-SWARM.md).

## Status

**Status as of 2026-12-30** · [Swarm results and limits](experiments/swarm-control/README.en.md)

**[BAEKGU Unit 1 Isaac Lab evaluation, Korean](experiments/unit1-isaac-0101/README.md)** · At a total mass of 2.9 kg, all 50,000 simulated environments stayed upright during a 14-second forward crawl. In a separate sample with different seeds, one of 8,192 environments exceeded the estimated servo load threshold. Physical load capacity and endurance remain unverified.

Earlier C018 gait, actuator and deploy-path evaluations are documented in simulation. A stance-offset bug (legs nearly straight in every policy since the robustness training) was found and fixed on 2026-12-22; the retrained policy now stands and walks in the designed stance in simulation (see the [current-results table](experiments/gait-c018/README.md)). After fixing the PhysX solver settings, the simulated robot trots with all four legs extended at the 2.3 kg test mass, but estimated joint torque still exceeds the servo's rated torque; see the [current-results table](experiments/gait-c018/README.md). Results recorded before that fix are kept as history only. All 12 physical servos have been checked for communication and no-load motion before assembly ([servo record](experiments/servo-arrival/README.md)); communication-loss stop, load and thermal tests are NOT_RUN. Physical BAEKGU operation, sim-to-real transfer, and multi-robot operation are not validated. See the [experiment index](docs/EXPERIMENTS.en.md) and [verification ledger](docs/VERIFICATION.md).

## Robot family

![BAEKGU, white-shell reference model in Isaac Sim 5.1](docs/media/baekgu-white.webp)

*BAEKGU reference model (Isaac Sim 5.1)*

| Robot | Color | Status |
|---|---|---|
| BAEKGU (백구) | White | First prototype in development |
| HWANGGU (황구) | Yellow | Planned |
| HEUKGU (흑구) | Black | Planned |

![Color preview in Isaac Sim 5.1, left to right: HEUKGU, HWANGGU, BAEKGU](docs/media/baekgu-trio.webp)

## Sim-to-sim test

![Policy #6, trained in Isaac Lab, walking in MuJoCo](docs/media/baekgu-mujoco-policy6.webp)

*Policy #6, trained in Isaac Lab, walking in MuJoCo (2026-12-24, simulation) · [Record (Korean)](mujoco_sim/README.md)*

## Quick links

| Topic | Links |
|---|---|
| Status and evidence | [Experiment index](docs/EXPERIMENTS.en.md) · [Test list (Korean)](experiments/README.md) · [Verification ledger (Korean)](docs/VERIFICATION.md) · [Requirements (Korean)](docs/REQUIREMENTS.md) · [Changelog](CHANGELOG.md) |
| Physical BAEKGU | [Hardware](hardware/README.en.md) · [BAEKGU Unit 1 design (Korean)](hardware/yertle_c018/README.md) · [Deploy and phone control (Korean)](robot/deploy/README.md) · [C++ ROS 2 command guard (Korean)](robot/ros2/README.md) · [STS bus tools (Korean)](robot/sts_bus/README.md) |
| Quadruped locomotion | [Gait training and evaluation (Korean)](experiments/gait-c018/README.md) · [Isaac Lab](isaac_lab/README.en.md) · [MuJoCo cross-check (Korean)](mujoco_sim/README.md) |
| Multi-robot coordination | [C++ ROS 2 distributed control (Korean)](robot/swarm_ros2/README.md) · [Three robots with MAPPO in Isaac Lab (Korean)](isaac_lab/swarm/README.md) · [Two-robot following](experiments/swarm-control/README.en.md) · [Research plan (Korean)](docs/QUAD-SWARM.md) · [Code in progress, PR #157](https://github.com/acestarkzip/baekgu/pull/157) |
| ROS 2, SLAM, Nav2 | [Simulated navigation trial](experiments/ros2-nav/README.en.md) · [MuJoCo ROS 2 guide (Korean)](mujoco_sim/README.md) |
| MuJoCo simulation | [Model and how to run (Korean)](mujoco_sim/README.md) · [Low-speed gait (Korean)](experiments/low-speed-gait/README.md) |
| Isaac Lab simulation and training | [Isaac Lab guide](isaac_lab/README.en.md) · [C018 gait record (Korean)](experiments/gait-c018/README.md) |
| Inherited Yertle | [Original README](yertle/README.en.md) · [CAD](yertle/design/README.en.md) · [Firmware and UI](yertle/software/README.en.md) · [PyBullet training](yertle/learning/README.en.md) · [ROS 2](yertle/ros2/README.en.md) |
| Robot models | [URDF and simulation model](simulation/README.en.md) |
| Build log on the website (Korean) | [1: choosing the servo](https://www.sssrobotics.com/archive/baekgu-c018-servo-gait-physics/) · [2: phone control](https://www.sssrobotics.com/archive/baekgu-real-robot-policy-phone-teleop/) · [3: servos arrive](https://www.sssrobotics.com/archive/baekgu-servo-arrival-rotor-inertia/) · [4: moving to MuJoCo](https://www.sssrobotics.com/archive/baekgu-rotor-inertia-policy-mujoco-sim2sim/) |
| Setup and roadmap | [Reproduction checklist (Korean)](docs/REPRODUCIBILITY.md) · [Machines (Korean)](docs/DEVELOPMENT_MACHINES.md) · [AWS cloud (Korean)](docs/CLOUD_ENVIRONMENT.md) · [Workflow (Korean)](docs/WORKFLOW.md) · [Ubuntu quick start](docs/UBUNTU.en.md) · [Long-term roadmap (Korean)](docs/QUAD-SWARM.md) |

## Folders

| Folder | What is in it |
|---|---|
| [robot/](robot/) | Code for the real robot: servo bus tools, gait, safety supervisor, phone control |
| [hardware/](hardware/README.en.md) | [BAEKGU Unit 1](hardware/yertle_c018/README.md), purchases and [legacy D2](hardware/d2/README.md) |
| [simulation/](simulation/README.en.md) | [BAEKGU Unit 1 URDF](simulation/yertle_c018/README.md) and earlier simulation models |
| [isaac_lab/](isaac_lab/README.en.md) | Walking policy training on GPU |
| [mujoco_sim/](mujoco_sim/README.md) | BAEKGU model, sim-to-sim, simulation driven from a phone |
| [experiments/](experiments/README.md) | Test records: servos, gait training, low-speed gait |
| [docs/](docs/) | Documents, linked in the [table above](#quick-links) |
| [yertle/](yertle/README.en.md) | Original Yertle reference material including CAD, PWM firmware, PyBullet, ROS 2, paper |

## Attribution

Original Yertle: Jerome Alexander Graves, Copyright (c) 2022, MIT License. See [LICENSE](LICENSE), [original README](yertle/README.en.md), and [NOTICE](NOTICE.en.md). BAEKGU is an independent derivative and is not an official Yertle product.

**Use case** · Compare intersection controllers and reproduce how velocity commands change when communication stops.
