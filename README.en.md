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
  <strong>C++17 · ROS 2 Jazzy · Python · Isaac Lab · MuJoCo · GitHub Actions</strong>
</p>

<p align="center">
  <a href="README.md">한국어</a> ·
  <a href="#distributed-control">Control</a> ·
  <a href="#debugging-example">Debugging</a> ·
  <a href="#try-it">Try it</a> ·
  <a href="#baekgu-unit-1">Unit 1</a> ·
  <a href="#quick-links">Demos</a> ·
  <a href="#folders">Code</a>
</p>

<p align="center">
  <a href="experiments/yertle-c018-weight/README.md"><img src="experiments/yertle-c018-weight/model.webp" width="50%" alt="BAEKGU Unit 1 in MuJoCo with a test mass on its back"></a>
  <a href="experiments/servo-arrival/README.md"><img src="experiments/servo-arrival/media/2026-12-22_11_two_boards_12_servos.jpg" width="46.4%" alt="Twelve physical servos wired to two bus adapters"></a><br>
  <sub>Unit 1 in MuJoCo &nbsp; · &nbsp; 12 physical servos before assembly</sub>
</p>

<p align="center">
  <a href="experiments/swarm-control/equal_margin_20270101.md#움직이는-그림"><img src="docs/media/crossing-circle6.en.gif" width="640" alt="Planar simulation of six robots, drawn as circles, swapping places across a ring. On the left the original controller jams in the middle and only three arrive in 60 s. On the right the new controller brings all six home in 28 s."></a><br>
  <sub>Planar simulation at 6x speed: six robots swap places across a ring. Robots are drawn as circles, not walking models.</sub>
</p>

- **[Two robots meeting head-on, 2/50 → 50/50](experiments/swarm-control/equal_margin_20270101.md)** · Planar simulation against the original controller, both with the same 2 cm safety margin. Random layouts did not improve.
- **[Command loss, 180/180 trials](robot/ros2/README.md)** · In ROS 2 and MuJoCo, commanded velocity reached zero within 0.52 s of the last input.
- **[Zero falls in 50,000 environments, 14 s forward walk](experiments/unit1-isaac-0101/README.md)** · Each independent Isaac Lab world ran one 2.9 kg robot, which walked 24 cm on average. This covers forward walking only: [some robots fell](#baekgu-unit-1) when walking backward or turning.

## Distributed control

**How should robots that meet head-on give way without blocking each other?** Each robot runs its own [ROS 2 node](robot/swarm_ros2/src/swarm_node.cpp). It chooses a velocity using its goal and its neighbors’ positions and velocities.

With a safety margin, the original control barrier function (CBF) controller keeps its distance, but it has no rule for which side to pass on, so robots that met head-on often ran out of time. The new controller **predicts how each robot would brake to a stop** and has every robot yield to the right.

<p align="center">
  <a href="experiments/swarm-control/equal_margin_20270101.md"><img src="docs/media/crossing-results.en.svg" width="800" alt="Successes out of 50 at the same safety margin, CBF then braking prediction. Head-on with 2 robots: 2 and 50. Circle swap with 6: 9 and 49. Four-way with 4: 30 and 49. Both three-robot crossings: 50 and 50. Random with 5: 45 and 45. Random with 10: 39 and 36."></a>
</p>

The chart shows the January 1 version. Both controllers used a 2 cm safety margin and the same starting conditions, with 50 trials per layout. A trial passed when all simulated disks stayed **at least 0.60 m apart**, center to center, and reached their goals **within the time limit** (30 s for the three-robot crossing, 60 s otherwise). Neither controller breached the distance. Three-robot crossings succeeded equally often, and mean time fell from 27.0 s to 19.7 s. **Random layouts did not improve.**

**Slow bodies no longer block each other** · With delay, packet loss, position noise and slower motion combined, successful four-way crossings rose [from 102 to 1,000 of 1,000](experiments/swarm-control/orca_comparison_20270102.md) (Korean). The controller now accounts for a robot moving slower than commanded. Against the published ORCA algorithm the success rate is similar: 5,471 and 5,369 of 5,600 trials.

**Open problems** · With late or lost messages the distance was breached in 6 of 5,600 trials (ORCA: 0). Three walking quadrupeds crossing in simulation are still to be tested.

[C++ controller](robot/swarm_ros2/src/brake_aware.cpp) · [Earlier failure analysis](experiments/swarm-control/cbf_guard_crossing_20261230.md) · [Trial data](experiments/swarm-control/equal_margin_20270101.csv) · [Reproduction commands](experiments/swarm-control/equal_margin_20270101.md#재현)

## Debugging example

**One odd message from a neighbor left a robot stopped until someone reset it.**

- **Reproduce** · A ROS 2 node received one message stamped 5 ms in the future, one out of order and one duplicate. Each latched a stop.
- **Cause** · On an odd message, the [receiving code](robot/swarm_ros2/src/controller.cpp) also threw away the last good position. The controller treated that as lost data and asked the command guard to stop.
- **Fix** · Only the odd message is ignored. The last good position stays usable until its original 0.3 s deadline. Stamps up to 50 ms ahead are accepted as clock differences.
- **Check** · Robots keep moving in all three cases. They still stop when only odd messages arrive or a value is invalid. The [unit tests](robot/swarm_ros2/test/test_controller.cpp) and [ROS 2 integration test](robot/swarm_ros2/test/three_robots_integration.launch.py) cover this, and [GitHub Actions](.github/workflows/swarm-ros2-jazzy.yml) runs them whenever the swarm code changes.

Verified in simulation. [Full record, Korean](experiments/swarm-control/brake_aware_crossing_20261230.md#이상한-메시지-하나에-영구-정지하던-문제)

## Try it

A C++ compiler is enough to recompute the head-on comparison above, without ROS.

```bash
git clone --depth 1 https://github.com/acestarkzip/baekgu.git && cd baekgu
S=robot/swarm_ros2; G=robot/ros2/baekgu_safety
g++ -std=c++17 -O2 -I$S/include -I$G/include $S/experiments/scenario_eval.cpp $S/src/controller.cpp $S/src/brake_aware.cpp $G/src/command_guard.cpp -o /tmp/scenario_eval
for mode in cbf brake; do
  /tmp/scenario_eval headon2 $mode 0.02 0 0 1 0 5001 50 | awk -F, -v m=$mode 'NR>1 {ok += $11} END {print m, ok "/" NR-1}'
done
# cbf 2/50
# brake 50/50
```

These counts come from GCC on Linux. Other standard libraries, such as Clang’s on macOS, draw different random starting positions, so the counts may differ slightly. To launch nodes for three robots in ROS 2 Jazzy, follow the [swarm guide, Korean](robot/swarm_ros2/README.md#단순-모델-실행과-시험).

## BAEKGU Unit 1

**Unit 1 is the current 12-joint prototype, still awaiting assembly.** It keeps the leg proportions of the open-source Yertle design with new mounts for STS3215-C018 smart servos. A [dedicated Python module](robot/deploy/unit1.py) defines joint zeros, knee linkage geometry, gait and protection settings.

| Test | Findings |
|---|---|
| [Servo bench](experiments/servo-arrival/README.md) | All 12 servos responded and moved through ±10° without load. Load, heat and physical stopping after link loss remain untested. |
| [MuJoCo](experiments/unit1-runtime-0101/README.md) | With the Unit 1 code at 2.6 kg, all 60 runs ended in a seated stop after walking and turning. At 2.9 kg, 5 of 60 runs triggered a protective stop before sitting. |
| [Isaac Lab, 14 s forward](experiments/unit1-isaac-0101/README.md) | Across 50,000 environments at 2.9 kg, robots walked 24 cm on average, against about 46 cm at the commanded speed. Peak estimated servo RMS load reached 98.85% of the reference torque. With different seeds, 1 of 8,192 environments exceeded 100%. |
| [Isaac Lab, longer walks and other motions](experiments/night-0102/README.md) | None of 8,192 robots fell during a 120 s forward walk at 2.6 kg, but 3 ended behind their starting point. In 30 s tests at 2.9 kg, 407 of 8,192 fell walking backward, and 741 and 724 fell turning left and right. |

These results support a **2.6 kg total mass target** for the build. Next comes a [fit check with four printed parts](hardware/yertle_c018/README.md#먼저-할-일). Physical walking and load capacity remain unverified.

[Design and assembly](hardware/yertle_c018/README.md) · [Print settings](hardware/yertle_c018/prints.csv) · [Unit 1 URDF](simulation/yertle_c018/baekgu_yertle_c018.urdf) · [Servo tools](robot/sts_bus/README.md) · [Design comparison](docs/DESIGN_COMPARISON.md)

## Quick links

[Experiment index](docs/EXPERIMENTS.en.md) · [Verification ledger](docs/VERIFICATION.md) · [Reproduction guide](docs/REPRODUCIBILITY.md) · [Roadmap](docs/QUAD-SWARM.md) · [Changelog](CHANGELOG.md)

<details>
<summary><strong>Earlier model demos</strong> · Phone control, policy transfer and legacy parts</summary>

> **Legacy models** · Use [D2](hardware/d2/README.md) to reproduce earlier experiments. Keep its parts and calibration files separate. Policy #6 from the [earlier model](simulation/baekgu.urdf) needs adaptation because Unit 1 uses different joint zeros and signs.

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
