"""Publication-path checks with stub ROS/MuJoCo; not a simulator test."""
import importlib.util
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np


def box(**kwargs):
    return types.SimpleNamespace(**kwargs)


def header():
    return box(stamp=box(sec=0, nanosec=0), frame_id="")


def vector():
    return box(x=0.0, y=0.0, z=0.0)


def quaternion():
    return box(w=1.0, x=0.0, y=0.0, z=0.0)


def pose_stamped():
    return box(header=header(), pose=box(position=vector(), orientation=quaternion()))


def transform_stamped():
    return box(header=header(), child_frame_id="", transform=box(translation=vector(), rotation=quaternion()))


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeNode:
    def __init__(self, *args, **kwargs):
        self.subscribed = []

    def create_subscription(self, kind, topic, callback, qos):
        self.subscribed.append(topic)
        return object()

    def create_publisher(self, kind, topic, qos):
        return Publisher()


class Estimator:
    def __init__(self, x):
        self.x = x
        self.samples = 0

    def update(self, joints, quaternion_value, body_gyro):
        self.samples += 1
        return np.array([self.x, 0.0, 0.0])


def load_smoke():
    mujoco = types.ModuleType("mujoco")
    mujoco.mjtObj = box(mjOBJ_BODY=1)
    mujoco.mj_objectVelocity = lambda model, data, kind, bid, result, local: None
    rclpy = types.ModuleType("rclpy")
    executors = types.ModuleType("rclpy.executors")
    executors.SingleThreadedExecutor = object
    node = types.ModuleType("rclpy.node")
    node.Node = FakeNode
    geometry = types.ModuleType("geometry_msgs")
    geometry_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msg.PoseStamped = pose_stamped
    geometry_msg.TransformStamped = transform_stamped
    geometry_msg.Twist = object
    rosgraph = types.ModuleType("rosgraph_msgs")
    rosgraph_msg = types.ModuleType("rosgraph_msgs.msg")
    rosgraph_msg.Clock = lambda: box(clock=box(sec=0, nanosec=0))
    tf = types.ModuleType("tf2_ros")
    tf.TransformBroadcaster = object
    modules = {"mujoco": mujoco, "rclpy": rclpy, "rclpy.executors": executors, "rclpy.node": node,
               "geometry_msgs": geometry, "geometry_msgs.msg": geometry_msg,
               "rosgraph_msgs": rosgraph, "rosgraph_msgs.msg": rosgraph_msg, "tf2_ros": tf}
    deploy = str(Path(__file__).resolve().parents[1] / "robot" / "deploy")
    with mock.patch.dict(sys.modules, modules), mock.patch.object(sys, "path", [deploy, *sys.path]):
        spec = importlib.util.spec_from_file_location("swarm_smoke_test", Path(__file__).with_name("swarm_ros_smoke.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


class PublicationTest(unittest.TestCase):
    def setUp(self):
        self.module = load_smoke()
        sim = object.__new__(self.module.SharedWorld)
        sim.model = object()
        sim.data = box(time=1.0, xpos=np.array([[5., 0., 0.25], [3., 0., 0.25]]),
                       xquat=np.array([[1., 0., 0., 0.], [1., 0., 0., 0.]]), qpos=np.zeros(24))
        sim.bases = {"baekgu": 0, "hwanggu": 1}
        sim.qids = {"baekgu": list(range(12)), "hwanggu": list(range(12, 24))}
        sim.estimators = {"baekgu": Estimator(0.6), "hwanggu": Estimator(-0.6)}
        sim.estimates = {}
        sim.odom_error_sq = {n: 0.0 for n in sim.bases}
        sim.odom_error_max = {n: 0.0 for n in sim.bases}
        sim.odom_count = 0
        sim.gap_error_sq = 0.0
        sim.pubs = {n: Publisher() for n in sim.bases}
        sim.pose_sent = {n: 0 for n in sim.bases}
        sim.clock_pub, sim.clock_sent = Publisher(), 0
        sim.transforms = box(sendTransform=lambda tf: None)
        self.sim = sim

    def test_estimate_is_published_not_truth_and_pose_dropout_is_effective(self):
        self.sim.pose_source = "leg_odom"
        self.sim.publish_state(loss_start=11.0, fault="pose")
        self.assertEqual(self.sim.pubs["baekgu"].messages[0].pose.position.x, 0.6)
        self.assertEqual(self.sim.pubs["hwanggu"].messages[0].pose.position.x, -0.6)
        self.assertEqual(self.sim.odom_count, 1)
        self.assertGreater(self.sim.odom_error_sq["baekgu"], 0)
        self.sim.data.time = 11.0
        self.sim.publish_state(loss_start=11.0, fault="pose")
        self.assertEqual(self.sim.pose_sent, {"baekgu": 1, "hwanggu": 2})
        self.assertEqual(self.sim.estimators["baekgu"].samples, 2)

    def test_oracle_mode_still_publishes_ground_truth(self):
        self.sim.pose_source = "oracle"
        self.sim.publish_state(loss_start=11.0, fault="pose")
        self.assertEqual(self.sim.pubs["baekgu"].messages[0].pose.position.x, 5.0)
        self.assertEqual(self.sim.odom_count, 0)

    def test_follower_subscribes_to_estimated_poses_only(self):
        follower = self.module.Follower("estimated_pose")
        self.assertIn("/baekgu_swarm_sim_test/baekgu/estimated_pose", follower.subscribed)
        self.assertIn("/baekgu_swarm_sim_test/hwanggu/estimated_pose", follower.subscribed)
        self.assertFalse(any("oracle_pose" in topic for topic in follower.subscribed))

    def test_declared_initial_gap_and_invalid_values(self):
        self.assertEqual(self.module.initial_positions(1.2), (("baekgu", 0.6), ("hwanggu", -0.6)))
        self.assertEqual(self.module.initial_positions(0.9), (("baekgu", 0.45), ("hwanggu", -0.45)))
        for gap in (float("nan"), float("inf"), 0.6, 2.1):
            with self.subTest(gap=gap), self.assertRaises(ValueError):
                self.module.initial_positions(gap)

    def test_sensor_seeds_keep_previous_defaults_and_reject_invalid(self):
        self.assertEqual(self.module.sensor_seeds(10), {"baekgu": 10, "hwanggu": 11})
        self.assertEqual(self.module.sensor_seeds(20), {"baekgu": 20, "hwanggu": 21})
        for seed in (-1, 2**32 - 1):
            with self.subTest(seed=seed), self.assertRaises(ValueError):
                self.module.sensor_seeds(seed)

    def test_unsaturated_gap_can_change_follower_command(self):
        from swarm_core import Sample, follower_command
        exact, _ = follower_command(1.0, Sample(0.45, 1.0), Sample(-0.45, 1.0))
        shifted, _ = follower_command(1.0, Sample(0.44, 1.0), Sample(-0.45, 1.0))
        self.assertLess(exact, 0.10)
        self.assertLess(shifted, exact)


if __name__ == "__main__":
    unittest.main()
