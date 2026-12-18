# STEP 03 — ROS 2 integration smoke (simulation only)

Frozen STEP 02: baseline/isaac-trio-operator-20261218 at
af5fb2a376294649ba7253b89079886e48783373 (user reports keyboard control works;
reverse walking improvement deferred; push and PR CI passed).
Original walk baseline c9a24006 is also unchanged.

## Architecture and reuse

- Original isaac_lab/ros2_bridge.py OmniGraph node types, playback tick,
  simulation time and clock publisher wiring are reused in trio_isaac_ros.py.
  One graph and one native /clock. Joint state publication uses the GPU-safe
  sidecar path described below, rather than ROS2PublishJointState.
- The upstream direct joint target subscriber/controller is intentionally not
  attached: OperatorGait from STEP 02 remains the sole writer. No changes to
  its waveform, IK, physics configuration, torque cap or speed cap.
- Isaac Sim's bundled ROS libraries and system ROS Python are kept separate.
  A system ROS 2 sidecar receives Twist, sends bounded commands over private
  same-user Unix datagrams and publishes simulation-ground-truth odom + TF.
  This avoids importing system Python 3.12 rclpy into Isaac Python 3.11.
- DDS domain 76, local-only, FastDDS. No physical transport. Use a fresh
  terminal with no ROS setup sourced to launch Isaac; the launcher sources
  /opt/ros/jazzy/setup.bash or /opt/ros/humble/setup.bash only in the sidecar.
  No auto-install. Use --ros-setup explicitly if both distributions installed.
  Native bridge must actually initialize; DDS smoke fails if not.
- /{baekgu,hwanggu,heukgu}/cmd_vel (Twist),
  /{robot}/joint_states (JointState, live Isaac Lab GPU tensors via sidecar),
  /{robot}/odom (Odometry, ground truth relative to world-aligned odom),
  /{robot}/control_state (String JSON, request/normalized actual gait input,
  watchdog counts); global /clock, /tf, /tf_static.
  TF is world -> {robot}/odom -> {robot}/base_link only.
  Full URDF link TF, sensor fusion and hardware odometry are NOT implemented.
- Twist linear x/y [-.15,.15] m/s, angular z [-.5,.5] rad/s; normalized
  requests scale the STEP02 gait. Measured speed is not calibrated to these
  values. Reject nonfinite/unsupported axes or over-limit values to neutral.
  Per-robot 0.5s monotonic receipt watchdog, then existing bounded ramp to
  neutral stance. No promise of instantaneous physical stop.
- ROS-only mode is opt-in, keyboard/auto remain separate.
  Manual ROS mode records data but does not claim automated validation.

## Run in existing Ubuntu environment

From a clean unsourced terminal, with existing Isaac Lab and ROS 2 installation:

    python3 baekgu/simulation/run_original_isaac.py \
      --source ~/baekgu_runs/trio_XUyDw1 --out <new external output> \
      --seconds 40 --control ros --view side

Automatic test after joint_states, native clock, odom and TF have arrived:
1. Send forward command at 10 Hz to one robot for 4 simulated seconds.
2. Stop sending (no explicit zero) for 2 simulated seconds.
3. Require addressed robot displacement >=0.07m, other robots <=0.04m,
   watchdog event and near-zero normalized motion, <=0.025m drift in final
   ~0.7s. Repeat for each robot. This is smoke, not calibrated tracking.
4. Require all 12 expected named joints on each DDS stream, advancing clock,
   odom and distinct base TF frames; actual rosbag2 metadata with nonzero
   counts on all 15 expected topics and clean recorder shutdown.
5. Require complete Isaac physics smoke and clean owned-process cleanup.
   All three phases must pass; static CI alone is not enough.

Artifacts: preview/trace.csv, preview/summary.json, preview.log,
ros_sidecar.log, ros_summary.json, rosbag.log, rosbag/metadata.yaml,
execution.json. Bag is recorded with system ROS 2 CLI; do not play back
cmd_vel on real robots. Manual run with --ros-manual for custom command
tests, not scored as automatic PASS.

Static CI compiles integration code and tests private IPC, routing,
rejected commands and watchdog. Actual Isaac native graph, ROS DDS,
bag recording and physics have not yet run in this development session.
No CAD/STL/URDF/firmware, checkpoint or hardware changes. Purchase HOLD.

## Isaac Sim 5.1 startup correction (2026-12-18)

User screenshot showed "ROS2 Bridge startup failed" with an empty stage.
The earlier launcher relied on automatic internal ROS distro discovery; the
corrected launcher resolves the installed Isaac package through the existing
Isaac Lab Python launcher and explicitly supplies the matching bundled
ROS_DISTRO, RMW_IMPLEMENTATION and LD_LIBRARY_PATH before launching Kit.
System ROS stays in the separate sidecar. No persistent environment changes.
The backend's documented get_startup_status() must be true before spawning.
Look for STEP03_NATIVE_ROS_ENV and STEP03_BRIDGE_BACKEND_READY in the logs.
If startup still fails, preserve preview.log and ros_sidecar.log; the exact
underlying loader error is not known from the screenshot alone. No hardware
or locomotion changes, no install or upgrade, no claim of DDS runtime PASS.
Reference: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html

## GPU joint-state compatibility correction

User screenshot after the domain_id correction shows all three robots and
TrioROSGraph, with getDofProjectedJointForces reporting expected device 0,
received device -1. Identical symptom is reported in
https://github.com/isaac-sim/IsaacSim/issues/237.

Do not change the proven GPU simulation to CPU or change actuator physics.
Remove only the three native ROS2PublishJointState nodes from the active graph.
Retain native clock and ROS backend checks. Read live named joint positions
and velocities from the existing Isaac Lab articulation GPU tensors at 25 Hz,
serialize to the existing private IPC channel and publish JointState in the
system ROS sidecar. Effort is intentionally empty (not measured); no invented
torque or zero substitution. Validate all 12 names, 12 finite positions,
12 finite velocities and empty effort for each robot. The original upstream
bridge file stays untouched. Existing 15-topic bag, movement, watchdog and
cleanup gates are unchanged. Runtime validation on Ubuntu is still required.
