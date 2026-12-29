#!/usr/bin/env python3
"""Two robots in one MuJoCo world with ROS 2 messages. SIMULATION ONLY.

Default pose topics are simulator ground truth. An optional leg-odometry proxy
uses simulated proprioception and a declared initial alignment; it is not SLAM
or a real sensor. Run only on an isolated ROS domain with hardware disconnected.
This is not a collision-avoidance or hardware safety controller.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot/deploy"))
from crawl_gait import CrawlController, JOINTS  # noqa: E402
from swarm_core import ClockProgressWatchdog, Sample, guarded_follower_command  # noqa: E402
from swarm_leg_odom import AlignedLegOdometry  # noqa: E402

PREFIX = "/baekgu_swarm_sim_test"
ROBOTS = ("baekgu", "hwanggu")
DT = 0.02


def initial_positions(gap):
    """Declared symmetric start frame for simulation, in metres."""
    if not math.isfinite(gap) or not 0.7 <= gap <= 2.0:
        raise ValueError("initial gap must be finite and between 0.7 and 2.0 m")
    return (("baekgu", gap / 2), ("hwanggu", -gap / 2))


def sensor_seeds(seed):
    """Use independent, reproducible synthetic noise streams per robot."""
    if not isinstance(seed, int) or not 0 <= seed <= 2**32 - 2:
        raise ValueError("sensor seed must be between 0 and 4294967294")
    return {"baekgu": seed, "hwanggu": seed + 1}


def stamp(msg, t):
    ns = max(0, int(round(t * 1_000_000_000)))
    msg.sec, msg.nanosec = divmod(ns, 1_000_000_000)


class SharedWorld(Node):
    def __init__(self, path, pose_source="oracle", initial_gap=1.2, sensor_seed=10):
        super().__init__("shared_world", namespace=PREFIX)
        starts = initial_positions(initial_gap)
        seeds = sensor_seeds(sensor_seed)
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        if self.model.nu != 24:
            raise ValueError(f"expected 24 actuators, got {self.model.nu}")
        self.substeps = round(DT / self.model.opt.timestep)
        if self.substeps < 1 or abs(self.substeps * self.model.opt.timestep - DT) > 1e-9:
            raise ValueError("physics timestep is incompatible with 20ms control")
        self.bases, self.ids, self.qids, self.gait = {}, {}, {}, {}
        self.pose_source = pose_source
        if pose_source not in ("oracle", "leg_odom"):
            raise ValueError("unknown pose source")
        self.pose_topic = "oracle_pose" if pose_source == "oracle" else "estimated_pose"
        self.estimators, self.estimates = {}, {}
        self.odom_error_sq = {n: 0.0 for n in ROBOTS}
        self.odom_error_max = {n: 0.0 for n in ROBOTS}
        self.odom_count = 0
        self.gap_error_sq = 0.0
        self.cmd = {n: 0.0 for n in ROBOTS}
        self.cmd_at = {n: -1e9 for n in ROBOTS}
        self.received = {n: 0 for n in ROBOTS}
        self.follower_zero_after_loss = 0
        self.pose_sent = {n: 0 for n in ROBOTS}
        self.clock_sent = 0
        self.heights = {n: float("inf") for n in ROBOTS}
        self.min_distance = float("inf")
        self.cross_steps = 0
        self.pubs = {}
        self.subs = []
        stand = {"shoulder": 0.0, "thigh": 0.35, "shin": -0.52}
        for name, x in starts:
            self.bases[name] = self.model.body(f"{name}_base_link").id
            free = self.model.joint(f"{name}_base").id
            qadr = self.model.jnt_qposadr[free]
            self.data.qpos[qadr:qadr + 2] = (x, 0.0)
            self.ids[name], self.qids[name], initial = [], [], []
            for joint in JOINTS:
                full = f"{name}_{joint}"
                q = stand[joint.rsplit("_", 1)[1]]
                jid, aid = self.model.joint(full).id, self.model.actuator(full).id
                self.data.qpos[self.model.jnt_qposadr[jid]] = q
                self.data.ctrl[aid] = q
                self.ids[name].append(aid)
                self.qids[name].append(int(self.model.jnt_qposadr[jid]))
                initial.append(q)
            self.gait[name] = CrawlController(dt=DT)
            self.gait[name].start_from(initial)
            if pose_source == "leg_odom":
                # Known starting x/y/yaw is an experiment assumption, not a
                # localization measurement. No simulator position enters odom.
                from nav_sim import LegOdometry
                self.estimators[name] = AlignedLegOdometry(
                    LegOdometry(), (x, 0.0, 0.0), seed=seeds[name], dt=DT)
            self.pubs[name] = self.create_publisher(PoseStamped, f"{PREFIX}/{name}/{self.pose_topic}", 10)
            self.subs.append(self.create_subscription(Twist, f"{PREFIX}/{name}/cmd_vel",
                                lambda msg, n=name: self.on_command(n, msg), 10))
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.transforms = TransformBroadcaster(self)
        mujoco.mj_forward(self.model, self.data)
        if pose_source == "leg_odom":
            # Verify, using simulation truth only as a setup check, that this
            # particular world matches the explicitly assumed initial frame.
            for name, x in starts:
                bid = self.bases[name]
                w, qx, qy, qz = self.data.xquat[bid]
                yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                if np.linalg.norm(self.data.xpos[bid, :2] - np.array([x, 0.0])) > 1e-3 or abs(yaw) > 1e-3:
                    raise ValueError(f"{name} world does not match assumed initial x/y/yaw")

    def on_command(self, name, msg):
        vx = float(msg.linear.x)
        self.cmd[name] = min(0.1, max(-0.1, vx)) if math.isfinite(vx) else 0.0
        self.cmd_at[name] = float(self.data.time)
        self.received[name] += 1
        if name == "hwanggu" and self.data.time >= 11.4 and abs(self.cmd[name]) < 1e-9:
            self.follower_zero_after_loss += 1

    def publish_state(self, loss_start, fault):
        now = float(self.data.time)
        if fault != "clock" or now < loss_start:
            c = Clock()
            stamp(c.clock, now)
            self.clock_pub.publish(c)
            self.clock_sent += 1
        if self.pose_source == "leg_odom":
            for name in ROBOTS:
                velocity = np.zeros(6, dtype=float)
                mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                         self.bases[name], velocity, 1)
                self.estimates[name] = self.estimators[name].update(
                    self.data.qpos[self.qids[name]], self.data.xquat[self.bases[name]], velocity[:3])
                # Ground truth is read solely for evaluation, not the pose topic.
                error = float(np.linalg.norm(self.estimates[name][:2] - self.data.xpos[self.bases[name], :2]))
                self.odom_error_sq[name] += error * error
                self.odom_error_max[name] = max(self.odom_error_max[name], error)
            true_gap = float(self.data.xpos[self.bases["baekgu"], 0] - self.data.xpos[self.bases["hwanggu"], 0])
            est_gap = float(self.estimates["baekgu"][0] - self.estimates["hwanggu"][0])
            self.gap_error_sq += (true_gap - est_gap) ** 2
            self.odom_count += 1
        for name in ROBOTS:
            bid = self.bases[name]
            pos, quat = self.data.xpos[bid], self.data.xquat[bid]
            if name != "baekgu" or fault != "pose" or now < loss_start:
                p = PoseStamped()
                stamp(p.header.stamp, now)
                p.header.frame_id = "sim_world"
                if self.pose_source == "leg_odom":
                    x, y, yaw = self.estimates[name]
                    p.pose.position.x, p.pose.position.y, p.pose.position.z = float(x), float(y), 0.0
                    p.pose.orientation.w, p.pose.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
                else:
                    p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, pos)
                    p.pose.orientation.w, p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z = map(float, quat)
                self.pubs[name].publish(p)
                self.pose_sent[name] += 1
            # Simulation truth visualisation only, not odometry or localisation.
            tf = TransformStamped()
            stamp(tf.header.stamp, now)
            tf.header.frame_id = "sim_world"
            tf.child_frame_id = f"{name}/base_link"
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, pos)
            tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = map(float, quat)
            self.transforms.sendTransform(tf)

    def step(self):
        now = float(self.data.time)
        for name in ROBOTS:
            vx = self.cmd[name] if 0 <= now - self.cmd_at[name] <= 0.5 else 0.0
            targets = self.gait[name].step((vx, 0.0, 0.0))
            if len(targets) != 12 or not np.isfinite(targets).all():
                raise RuntimeError("invalid simulated joint targets")
            self.data.ctrl[self.ids[name]] = targets
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
            if not np.isfinite(self.data.qpos).all():
                raise RuntimeError("non-finite simulated position")
            for name in ROBOTS:
                self.heights[name] = min(self.heights[name], float(self.data.xpos[self.bases[name], 2]))
            a, b = (self.data.xpos[self.bases[n], :2] for n in ROBOTS)
            self.min_distance = min(self.min_distance, float(np.linalg.norm(a - b)))
            roots = set(self.bases.values())
            touching = False
            for i in range(self.data.ncon):
                c = self.data.contact[i]
                ra = int(self.model.body_rootid[self.model.geom_bodyid[c.geom1]])
                rb = int(self.model.body_rootid[self.model.geom_bodyid[c.geom2]])
                if {ra, rb} == roots:
                    touching = True
                    break
            self.cross_steps += int(touching)


class Follower(Node):
    def __init__(self, pose_topic="oracle_pose"):
        super().__init__("follower", namespace=PREFIX)
        self.samples = {n: None for n in ROBOTS}
        self.received = {n: 0 for n in ROBOTS}
        self.now = None
        self.clock_received = 0
        self.mode = "missing_clock"
        self.watchdog = ClockProgressWatchdog(timeout=0.30)
        self.subs = [self.create_subscription(Clock, "/clock", self.on_clock, 10)]
        for name in ROBOTS:
            self.subs.append(self.create_subscription(PoseStamped, f"{PREFIX}/{name}/{pose_topic}",
                             lambda msg, n=name: self.on_pose(n, msg), 10))
        self.pub = self.create_publisher(Twist, f"{PREFIX}/hwanggu/cmd_vel", 10)

    def on_clock(self, msg):
        self.clock_received += 1
        now = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.watchdog.observe(now, time.monotonic()):
            self.now = now

    def on_pose(self, name, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples[name] = Sample(float(msg.pose.position.x), t)
        self.received[name] += 1

    def command(self, moving):
        vx, self.mode = guarded_follower_command(
            moving, self.watchdog, time.monotonic(), self.now,
            self.samples["baekgu"], self.samples["hwanggu"])
        m = Twist()
        m.linear.x = vx
        self.pub.publish(m)
        return vx


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--world", required=True, help="local generated shared_world.xml")
    p.add_argument("--out", required=True, help="new, empty directory outside the repository")
    p.add_argument("--fault", choices=("pose", "clock"), default="pose",
                   help="drop the selected leader pose or the clock topic after 11 simulated seconds")
    p.add_argument("--pose-source", choices=("oracle", "leg_odom"), default="oracle",
                   help="ground truth baseline or aligned simulated leg odometry")
    p.add_argument("--initial-gap", type=float, default=1.2,
                   help="initial centre-to-centre x gap in metres (0.7 to 2.0; default 1.2)")
    p.add_argument("--sensor-seed", type=int, default=10,
                   help="synthetic sensor noise base seed (default 10; second robot uses seed + 1)")
    args = p.parse_args()
    try:
        initial_positions(args.initial_gap)
        sensor_seeds(args.sensor_seed)
    except ValueError as exc:
        p.error(str(exc))
    if os.environ.get("ROS_DOMAIN_ID") != "215" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("use ROS_DOMAIN_ID=215 and ROS_LOCALHOST_ONLY=1 with hardware disconnected")
    world = Path(args.world).resolve(strict=True)
    out = Path(args.out).resolve()
    repo = Path(__file__).resolve().parents[1]
    if out == repo or repo in out.parents:
        raise SystemExit("output must be outside repository")
    out.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    sim = follower = executor = None
    try:
        sim = SharedWorld(world, pose_source=args.pose_source, initial_gap=args.initial_gap,
                          sensor_seed=args.sensor_seed)
        follower = Follower(pose_topic=sim.pose_topic)
        leader_pub = sim.create_publisher(Twist, f"{PREFIX}/baekgu/cmd_vel", 10)
        executor = SingleThreadedExecutor()
        executor.add_node(sim)
        executor.add_node(follower)
        # DDS discovery is not instantaneous. Do not silently bypass ROS.
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if (sim.pubs["baekgu"].get_subscription_count() >= 1
                and sim.pubs["hwanggu"].get_subscription_count() >= 1
                and follower.pub.get_subscription_count() >= 1
                and leader_pub.get_subscription_count() >= 1
                and sim.clock_pub.get_subscription_count() >= 1):
                break
        else:
            raise RuntimeError("ROS topic discovery timed out")
        rows = []
        follow_ticks = 0
        first_stale = None
        first_zero = None
        first_zero_mode = None
        fault_wall = None
        first_stale_wall = None
        clock_faults_before_injection = 0
        start = loss = after_stop = None
        wall_start = time.monotonic()
        for k in range(round(18 / DT)):
            now = float(sim.data.time)
            if k == round(3 / DT):
                start = [sim.data.xpos[sim.bases[n], :2].copy() for n in ROBOTS]
            if k == round(11 / DT):
                loss = [sim.data.xpos[sim.bases[n], :2].copy() for n in ROBOTS]
            if k == round(14 / DT):
                after_stop = sim.data.xpos[sim.bases["hwanggu"], :2].copy()
            if now >= 11.0 and fault_wall is None:
                fault_wall = time.monotonic()
            sim.publish_state(loss_start=11.0, fault=args.fault)
            # Process actual ROS subscriptions before calculating commands.
            for _ in range(16):
                executor.spin_once(timeout_sec=0.0)
            v = follower.command(moving=now >= 3.0)
            follow_ticks += int(follower.mode == "follow")
            if 3.0 <= now < 11.0 and follower.mode == "stale_clock":
                clock_faults_before_injection += 1
            expected_mode = "stale_pose" if args.fault == "pose" else "stale_clock"
            if now >= 11.0 and v == 0.0 and first_zero is None:
                first_zero, first_zero_mode = now, follower.mode
            if now >= 11.0 and follower.mode == expected_mode and first_stale is None:
                first_stale = now
                first_stale_wall = time.monotonic() - fault_wall
            lead = Twist()
            lead.linear.x = 0.06 if 3.0 <= now < 17.0 else 0.0
            leader_pub.publish(lead)
            for _ in range(16):
                executor.spin_once(timeout_sec=0.0)
            if k % 5 == 0:
                row = (now, float(sim.data.xpos[sim.bases["baekgu"], 0]),
                       float(sim.data.xpos[sim.bases["hwanggu"], 0]), v, follower.mode)
                if args.pose_source == "leg_odom":
                    row += (float(sim.estimates["baekgu"][0]), float(sim.estimates["hwanggu"][0]))
                rows.append(row)
            sim.step()
            # Keep DDS and the simulation clock near real time; do not share a
            # host clock with any physical robot.
            time.sleep(max(0.0, wall_start + (k + 1) * DT - time.monotonic()))
        if start is None or loss is None or after_stop is None:
            raise RuntimeError("missing evaluation snapshots")
        leader_move = float(loss[0][0] - start[0][0])
        follower_move = float(loss[1][0] - start[1][0])
        drift = float(np.linalg.norm(sim.data.xpos[sim.bases["hwanggu"], :2] - after_stop))
        with (out / "trajectory.csv").open("w", newline="") as f:
            w = csv.writer(f)
            header = ("sim_time_s", "leader_oracle_x_m", "follower_oracle_x_m", "follower_cmd_mps", "mode")
            if args.pose_source == "leg_odom":
                header += ("leader_est_x_m", "follower_est_x_m")
            w.writerow(header)
            w.writerows(rows)
        result = dict(world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                      pose_source="simulator_ground_truth" if args.pose_source == "oracle" else "simulated_leg_odom_assumed_initial_alignment",
                      pose_topic=sim.pose_topic, ros_domain=215, initial_gap_m=args.initial_gap,
                      sensor_seeds=sensor_seeds(args.sensor_seed) if args.pose_source == "leg_odom" else None,
                      fault=args.fault, fault_start_sim_s=11.0, timeout_s=0.30, leader_forward_m=leader_move,
                      follower_forward_m=follower_move, follower_final_drift_m=drift,
                      min_base_center_distance_m=sim.min_distance, cross_contact_physics_steps=sim.cross_steps,
                      min_body_height_m=sim.heights, poses_sent=sim.pose_sent,
                      clock_sent=sim.clock_sent, clock_received=follower.clock_received,
                      poses_received=follower.received, command_messages_received=sim.received,
                      follow_ticks=follow_ticks, first_stale_sim_s=first_stale,
                      first_stale_wall_after_fault_s=first_stale_wall,
                      first_zero_sim_s=first_zero, first_zero_mode=first_zero_mode,
                      clock_faults_before_injection=clock_faults_before_injection,
                      follower_zero_commands_received_after_loss=sim.follower_zero_after_loss,
                      final_mode=follower.mode)
        if args.pose_source == "leg_odom":
            if sim.odom_count == 0:
                raise RuntimeError("no odometry samples")
            result["odometry"] = {
                "sample_count": sim.odom_count,
                "position_rmse_m": {n: math.sqrt(sim.odom_error_sq[n] / sim.odom_count) for n in ROBOTS},
                "position_error_max_m": sim.odom_error_max,
                "x_gap_error_rmse_m": math.sqrt(sim.gap_error_sq / sim.odom_count),
                "initial_alignment": "known simulation start pose; no localization",
                "orientation_source": "simulator roll/pitch + noise; yaw integrated from simulated angular velocity",
                "joint_source": "simulated joint position + fixed synthetic zero error and quantization",
                "bias_calibration": "disabled; no real contact-based stationary detection",
                "quality_gate": "NOT_APPLIED; smoke_pass covers scenario checks, not odometry accuracy",
            }
        # Verify that the intended channel actually stopped while the other
        # kind of message continued; merely changing mode is not enough.
        fault_exercised = (
            sim.pose_sent["baekgu"] < 0.8 * sim.pose_sent["hwanggu"]
            and follower.clock_received > sim.pose_sent["baekgu"]
            if args.fault == "pose" else
            sim.clock_sent < 0.8 * sim.pose_sent["baekgu"]
            and follower.received["baekgu"] > follower.clock_received
        )
        result["fault_exercised"] = bool(fault_exercised)
        ok = (leader_move >= .05 and follower_move >= .05 and drift < .03
              and sim.min_distance >= .6
              and min(sim.heights.values()) >= .18 and sim.cross_steps == 0
              and follower.mode == expected_mode and min(sim.received.values()) > 0
              and min(follower.received.values()) > 0 and follow_ticks > 10
              and first_stale is not None and 11.0 <= first_stale < 17.0
              and first_stale_wall is not None and 0.0 <= first_stale_wall < 3.0
              and clock_faults_before_injection == 0
              and (args.fault != "clock" or first_stale_wall >= 0.15)
              and sim.follower_zero_after_loss > 0 and fault_exercised)
        result["smoke_pass"] = bool(ok)
        (out / "result.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        print(json.dumps(result, indent=2, allow_nan=False), flush=True)
        print("SWARM_ROS_SMOKE_OK" if ok else "SWARM_ROS_SMOKE_NEEDS_REVIEW", flush=True)
        return 0 if ok else 1
    finally:
        if executor is not None:
            executor.shutdown()
        if follower is not None:
            follower.destroy_node()
        if sim is not None:
            sim.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

