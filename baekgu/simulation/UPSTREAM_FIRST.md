# BAEKGU — upstream-first integration roadmap

2026-12-18. Development evidence, not formal qualification.

## 01. Preserve observed walking baseline
- `baseline/isaac-trio-walk-20261218`: `c9a24006a623babac32a4546ecb4d06ca7a12701`.
- User Ubuntu run `/home/ace/baekgu_runs/trio_isaac_ifPs2x`: 3517/4000 physics steps, 17.585 s, window closed, 0.7902/0.7912/0.7907 m world +X travel; max measured joint speed 3.375 rad/s, max tilt 5.61 deg, zero sampled non-shin contacts. Formal screen FAIL (incomplete); not a completed direction or hardware qualification. User observed all three walking.
- No writes to baseline branch or original design, CAD, STL, URDF, firmware or training checkpoints. Purchase HOLD.

## 02. Reuse original controls — development candidate
- Existing original gaitCalc and current-URDF IK remain the source of foot trajectories. Auto replay remains default. Opt-in keyboard mode uses Isaac Lab Se2Keyboard with per-robot selection; normalized input scales stride, not calibrated m/s. Lateral/yaw mapping and body pose are geometric adaptations, not verified original physical behavior.
- Arrow up/down: forward/backward; left/right: lateral; Z/X: yaw; B/H/K/G select white/yellow/black/all. Release movement keys to return to stance; P resets motion and pose. M/N change stride scaling. Q/E height +/-4 mm up to 8 mm, T/Y roll and U/I pitch +/-1 deg up to 3 deg. Select a robot then press movement keys again. Keep window focused. GUI mode only; no hardware IO.
- Record normalized requests, measured joint/body/contact state, command tick counts. Interactive smoke is not per-direction verification. No new RL training.
- Use `run_original_isaac.py --source <existing hashed asset run> --out <new run> --seconds 60 --control keyboard --view side`.
- Geometry self-tests verify old full-amplitude forward target and bounded direction/pose targets. Actual Isaac GUI operation and all movement directions remain unverified until Ubuntu execution.

## 03. Reuse upstream ROS 2 bridge (next)
Original `isaac_lab/ros2_bridge.py` OmniGraph publishes joint_states and clock, subscribes JointState joint_command. Original policy_node publishes Float64MultiArray joint_commands; message contract differs. First expose namespaced telemetry without a second joint target writer, then connect cmd_vel to the gait controller through one authority and watchdog. Add measured odom and TF separately; validate DDS isolation before hardware. Existing router is dry-run, not actual actuation.

## 04. Joystick
Reuse Isaac Lab teleoperation devices and command contract; operator selects each robot or all. Deadman and timeout. No new GUI required initially.

## 05. Original learning
Check upstream published checkpoint availability. Reuse flat/rough PPO and teacher-student distillation. Distillation is policy imitation, not a LeRobot expert dataset. Prior locally trained checkpoint did not walk successfully. No redundant training during basic control integration.

## 06. BAEKGU differentiators
Namespace/TF/odom, leader-follower, collision avoidance, cooperative missions, expert data recording and IL/LeRobot. Simultaneous open-loop walking is not swarm control.

## 07. KR hardware
Preserve original CAD/STL/firmware; evaluate domestic BOM, sample calibration, Real2Sim/Sim2Real only after required gates. No purchase approval.

CI: previous legacy PyBullet smoke failed because NumPy was missing; add dependency only, keep actual smoke. Static source/IK checks and historical PyBullet smoke are distinct from Isaac runtime. Current operator code is an unverified candidate until CI and local execution evidence are recorded.
