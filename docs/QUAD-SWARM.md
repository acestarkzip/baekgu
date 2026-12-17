# Project QUAD-SWARM / 개발 로드맵

Goal: AI-powered multi-robot command and control with at least two BAEKGU robots. All stages below are planned, not completed hardware or simulation claims.

| Phase | Goal / 목표 | Exit gate / 승인 기준 |
|---|---|---|
| v0.1 | Baseline, KR BOM, license review | Original hashes and attribution retained; candidate BOM reviewed; no unverified purchase |
| v0.2 | URDF → USD, single robot | 12 actuated joints, meshes, axes, limits, mass and contact behavior checked; stable standing |
| v0.3 | ROS 2 integration | cmd_vel, joint states, IMU, odom, TF; topic types and watchdog tested |
| v0.4 | Single physical robot | Fit sample, current/thermal limits, servo calibration, stand test and emergency stop |
| v0.5 | RL and imitation | Reproducible policy training, held-out evaluation and teacher/student observation audit |
| v0.6 | Sim2Real | Measured actuator model, domain randomization, constrained bench tests, staged gait |
| v0.7 | Two simulated robots | Namespace and TF isolation; leader/follower, collision and communication-loss tests |
| v0.8 | Two physical robots | Independent safe stop, separation distance, low-speed supervised demonstration |
| v0.9 | Command UI | Joystick/mobile input; command arbitration, deadman, telemetry and rosbag recording |
| v1.0 | Integrated evidence | Repeatable test logs, hardware BOM, known limitations, reproducible portfolio demo |

## Architecture target / 목표 구조

Operator → command arbiter → per-robot cmd_vel → locomotion policy → joint target adapter → sim or ESP32 transport. Telemetry feeds odom/TF, IMU, joint states, safety and rosbag. Use /baekgu_01 and /baekgu_02 namespaces with unique TF frame IDs; share simulation /clock deliberately. Namespace does not automatically make TF frame IDs unique. Leader/follower requires state estimation and collision safeguards. No direct real-hardware commands from an unvalidated learned policy.

Existing Yertle ROS policy publishes /joint_commands (Float64MultiArray); Isaac bridge subscribes /joint_command (JointState). Verify joint ordering, units, limits and message types before writing an adapter. Use one command authority per robot; stale command → safe stop. Teacher/student distillation is inherited; independent demonstrations and behavior cloning are future work.

Budget target: 500,000–1,000,000 KRW; whether two units fit this budget is unverified. Prototype one unit before committing to a second.

## Custom head deferred / 커스텀 머리 제작 보류

Use the existing Yertle body and original shell for the first robot. The prior custom smart-head design is retired. Prioritize simulation and RL/IL validation, compatible hardware procurement, physical assembly and safe Sim2Real testing. Start a new head design only after the baseline physical robot is completed and its basic locomotion is verified; revalidate physics and transfer after any mechanical modification.
