# STEP04 — Joystick integration (simulation only)

STEP03 frozen baseline: baseline/isaac-trio-ros-20261218 at
9bc35fd2740da379c7b240d1341eb31af3a7b9a8.
User run /home/ace/baekgu_runs/trio_ros_OBFzTo: 40 s, 8000/8000 steps,
3/3 isolation and watchdog checks, 15/15 bag topics, physics and ROS PASS,
clean shutdown, purchase HOLD. ROS summary SHA256:
ba2387a6aff80563291920c919b539056121c99775f2346717955c3daa30bd55.
No locomotion changes or new training.

## Existing components reused

ROS 2 joy/game_controller_node (SDL controller mapping) -> sensor_msgs/Joy
on /trio/joy -> small selection/deadman router -> existing three
namespaced geometry_msgs/Twist cmd_vel topics -> unchanged STEP03 IPC,
receiver watchdog and STEP02 OperatorGait in GPU Isaac Lab.
The original keyboard mode and STEP03 automatic test remain available.
No competing joint writer. ROS only on localhost, domain 76, FastDDS.
Graph-visible competing Joy or Twist publishers cause neutral commands;
this is not authentication or hardware safety certification.

Reference: https://github.com/ros-drivers/joystick_drivers/tree/ros2/joy

## SDL gamepad controls

A/cross = baekgu, B/circle = hwanggu, X/square = heukgu,
Y/triangle = all. Select with LB/L1 released and sticks centered.
D-pad up/down changes stride scale by .25 in [.25, 1], default .5.
LB/L1 is hold-to-move; first release and center, then press at center.
Left stick vertical/horizontal commands body x/y; right horizontal
commands yaw. ROS axis 1 forward, 0 left, 2 left yaw (positive).
Physical mapping must be confirmed for the actual SDL-supported device.
Release LB to send zero Twist; selection changes while held disarm.
Invalid input or more than one Joy publisher disarms; stale input after
.3 s disarms and stops forwarding, the existing .5 s receiver watchdog
then requests neutral with the unchanged gait ramp. Reconnection requires
neutral/release then a new deadman press. Do not use on physical robots.
Command maxima remain .15 m/s x/y and .5 rad/s yaw; scale is not calibrated
actual speed. No hardware torque or reverse quality certification.

## Automatic synthetic input trial (no controller needed)

Use existing clean terminal and ROS/Isaac setup:
python3 baekgu/simulation/run_original_isaac.py --source ~/baekgu_runs/trio_XUyDw1 --out <new external run> --seconds 50 --control ros --ros-joy synthetic --view side

A ROS Joy publisher supplies timestamped messages through the same subscriber
and router as the real device, rather than calling the gait directly.
Four phases, baekgu/hwanggu/heukgu/all. Each selects, raises scale to 1,
arms centered, moves forward 4 simulated seconds, then releases deadman
(or stops sending in heukgu phase). Each addressed robot must move >=7 cm,
unaddressed <=4 cm, final drift <=2.5 cm and normalized motion <.02.
Heukgu must show both input timeout and existing receiver watchdog.
Other phases must show deadman release and zero request. All four must
pass, speed scale must change at least twice, physics smoke and all
17 bag topics must pass, with clean shutdown. No actual gamepad is
claimed verified. Direction mapping is unit-tested; only forward physical
movement is scored here. Existing reverse quality remains deferred.

## Actual controller (only if already available)

No auto-install or purchase. In separate ROS terminal:
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS
ros2 run joy joy_enumerate_devices
ros2 run joy game_controller_node --ros-args -r joy:=/trio/joy -p device_id:=0 -p autorepeat_rate:=20.0 -p sticky_buttons:=false -p deadzone:=0.05

Use the enumerated device_id instead of 0 if needed. If joy is missing,
report it; don't install automatically. In clean Isaac terminal run
the same supervisor with --ros-joy gamepad --seconds 90. Start with
released LB and centered sticks. Do not run synthetic and gamepad
publishers together or other cmd_vel publishers. Stop external joy
driver with Ctrl+C after the simulation. Manual mode deliberately does
not award automatic PASS; hardware mapping, disconnect behavior and
manual directions need actual observation and logs.

## Artifacts
Existing preview/trace.csv, preview/summary.json, ros_summary.json,
execution.json and rosbag. Two added topics /trio/joy and /trio/joy_state
record raw inputs and routing status. Static CI compiles new code and
checks router behavior; actual DDS/physics trial and physical gamepad
are separate verification gates. Original CAD/STL/URDF/firmware and
baseline branches unchanged; purchase HOLD.
