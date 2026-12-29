# Shared-world ROS 2 leader/follower smoke (simulation only)

This early integration experiment exercises **one MuJoCo world**, 24 nominal
position actuators, two crawl controllers, a single `/clock`, two unique TF
child frames, and ROS 2 pose/velocity messages. It intentionally drops the
leader oracle-pose topic after 11 s and checks that the follower sends zero
after the 0.30 s simulated timestamp timeout. It logs trajectory and result
outside the repository.

The pose source is explicitly **simulator ground truth**, not SLAM, odometry,
relative perception, or a physical sensor. The test is straight-line,
deterministic, single-run, with a simulated message dropout. It does not model
the D2 actuator/thermal system, physical stopping distances, ROS network
failure, physical emergency stop, or prove G08. The minimum distance is between
base centers, not geometric clearance. The 0.6 m minimum in this smoke is a
simulation heuristic, not a real-world safety distance. If `/clock` freezes,
the simulated-time timeout cannot be assumed to advance. No hardware I/O.

## Requirements and safe scope

Use ROS 2 Jazzy and a Python 3.12 environment that imports `rclpy`, `mujoco`,
`numpy`, `geometry_msgs`, `rosgraph_msgs`, and `tf2_ros`. The input XML is the
user's already generated, locally stored two-robot `shared_world.xml` with
`baekgu_` and `hwanggu_` prefixes and 24 position actuators. It refers to local
mesh assets; it is not distributed here. Run only with physical robot control
disconnected, on the dedicated localhost-only ROS domain 215 with no existing
nodes. Do not use the `/baekgu_swarm_sim_test` topics on a physical robot.

Offline tests: `python3 -m unittest discover -s mujoco_sim -p test_swarm_core.py -v`.

The Ubuntu ROS/MuJoCo integration has NOT been run for this code yet. A passing
offline logic test does not establish successful DDS discovery or simulation.
