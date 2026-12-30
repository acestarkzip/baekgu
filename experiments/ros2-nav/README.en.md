# MuJoCo ROS 2 SLAM and Nav2 trial

[한국어](README.md) · **English**


Updated: 2026-12-24.

## Source and provenance

- Base repository commit: `1befbe05d172fc399227c4e484193e733e13c48e`.
- Applied local patch: `baekgu-mujoco-ros2-stiffness.patch`, SHA-256 `dbdf11f2c0febd4f59602b8d740d88e5ae730b0757e56420659949ecd8554e5a`.
- The ROS 2 drive run below was recorded in the 2026-12-24 12:30 handoff from a RoboStack ROS 2 Jazzy Linux CPU session. Its raw terminal log was not included, so this file preserves the reported result and identifies that provenance.

## Setup and test

- MuJoCo BAEKGU with the policy-free crawl gait, commanded at 0.1 m/s.
- Simulated room: two 4 × 3 m areas with an opening and fixed obstacles; 360-beam 2D lidar, 10 Hz, 12 m range and 1 cm range noise. These sensor settings are assumptions, not selected hardware.
- Automated route: `cd mujoco_sim && python3 nav/drive_test.py`.
- The route requires each goal to finish within 12 cm, uses `/ground_truth` only to score results, and sends navigation and manual motion through `/cmd_vel_raw` so collision_monitor can filter it.
- Three seeds were run as separate robot conditions. SLAM and Nav2 received simulated lidar, leg odometry and IMU; ground truth was not fed into either system.

## Reported result

| Seed | Goals reached | SLAM position error | Wall clearance | Falls |
|---|---:|---:|---:|---:|
| 0 | 3/3 | 1.5–3.7 cm | 6 cm | 0 |
| 1 | 3/3 | 0.3–3.7 cm | 5 cm | 0 |
| 2 | 3/3 | 0.1–2.8 cm | 5 cm | 0 |

The handoff reports `DRIVE_TEST_OK`. The `/stop` service kept the robot seated while motion commands continued; `/resume` let it stand and walk again.

## Independent offline checks in this review

On 2026-12-24, `test_nav_sim.py` passed 5 tests and `test_mujoco.py` passed 4 tests with Python 3.12.16 and MuJoCo 4.2.0. The isolated review checkout used the exact model XML and code from the base commit and patch, with minimal binary placeholder files for the visual-only STL references because the full repository could not be checked out in this environment. Those STL meshes have collisions disabled in the model; this check therefore exercises the XML dynamics and added logic, but does not verify original mesh rendering. The ROS 2 integration route was not rerun in this review environment.

## Limits and next checks

- The run used the crawl gait. Policy #6 is NOT_RUN; if used later, raise the crawl-oriented speeds in `nav/nav2.yaml` before evaluation.
- Lidar and IMU models are assumptions; neither sensor has been selected, and their mass is absent from the model.
- Glass, dark surfaces, thresholds, moving people, real sensors, physical walking and loaded servo response were not tested.
- Ubuntu apt ROS 2, RViz, the MuJoCo `--view` window and macOS execution are NOT_RUN.
- `/ground_truth` is scoring-only. Continue to route teleoperation through `/cmd_vel_raw`, and do not connect ground truth to SLAM or Nav2.
