"""Offline estimator/coordinate checks; no ROS, MuJoCo or hardware."""
import importlib.util
import math
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from swarm_leg_odom import AlignedLegOdometry


class FakeOdometry:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.calls = []

    def update(self, q, roll, pitch, yaw_rate, standing=False, dt=0.02):
        self.calls.append((q.copy(), roll, pitch, yaw_rate, standing, dt))


class TestAlignedLegOdometry(unittest.TestCase):
    def test_align_relative_odom_using_explicit_initial_pose(self):
        odom = FakeOdometry(x=1.0, y=2.0, yaw=0.1)
        est = AlignedLegOdometry(odom, (10, 20, math.pi / 2), seed=3)
        pose = est.update(np.zeros(12), (1, 0, 0, 0), (0, 0, 0))
        np.testing.assert_allclose(pose, (8, 21, math.pi / 2 + 0.1))
        self.assertEqual(len(odom.calls), 1)
        self.assertFalse(odom.calls[0][4])

    def test_does_not_use_simulator_global_yaw_as_heading(self):
        one = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=8)
        two = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=8)
        a = one.update(np.zeros(12), (1, 0, 0, 0), (0, 0, 0))
        b = two.update(np.zeros(12), (math.sqrt(0.5), 0, 0, math.sqrt(0.5)), (0, 0, 0))
        np.testing.assert_allclose(a, b)
        np.testing.assert_allclose(one.odom.calls[0][0], two.odom.calls[0][0])
        self.assertAlmostEqual(one.odom.calls[0][3], two.odom.calls[0][3])

    def test_rejects_invalid_samples(self):
        est = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=1)
        with self.assertRaises(ValueError):
            est.update(np.zeros(11), (1, 0, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            est.update(np.zeros(12), (0, 0, 0, 0), (0, 0, 0))
        with self.assertRaises(ValueError):
            est.update(np.zeros(12), (1, 0, 0, 0), (0, float('nan'), 0))
        with self.assertRaises(ValueError):
            AlignedLegOdometry(FakeOdometry(), (0, float('inf'), 0), seed=1)

    def test_seed_reproducibility_and_variation(self):
        one = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=10)
        same = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=10)
        other = AlignedLegOdometry(FakeOdometry(), (0, 0, 0), seed=20)
        np.testing.assert_array_equal(one.joint_zero, same.joint_zero)
        self.assertFalse(np.array_equal(one.joint_zero, other.joint_zero))
        for est in (one, same, other):
            est.update(np.zeros(12), (1, 0, 0, 0), (0, 0, 0))
        np.testing.assert_array_equal(one.odom.calls[0][0], same.odom.calls[0][0])
        self.assertEqual(one.odom.calls[0][3], same.odom.calls[0][3])

    def test_real_leg_odometry_remains_finite_on_fixed_joints(self):
        # nav_sim's unrelated policy/ROS functionality is stubbed; its actual
        # LegOdometry implementation and crawl leg geometry are retained.
        policy = types.ModuleType("policy_walk")
        supervisor = types.ModuleType("supervisor")
        supervisor.STOP, supervisor.Supervisor = "STOP", object
        deploy = str(Path(__file__).resolve().parents[1] / "robot" / "deploy")
        with mock.patch.dict(sys.modules, {"policy_walk": policy, "supervisor": supervisor}), \
             mock.patch.object(sys, "path", [deploy, *sys.path]):
            spec = importlib.util.spec_from_file_location("swarm_test_nav", Path(__file__).with_name("nav_sim.py"))
            nav = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(nav)
        est = AlignedLegOdometry(nav.LegOdometry(), (0.6, 0, 0), seed=7)
        stand = np.array([0.0, 0.35, -0.52] * 4)
        for _ in range(200):
            p = est.update(stand, (1, 0, 0, 0), (0, 0, 0))
        self.assertTrue(np.isfinite(p).all())
        self.assertLess(np.linalg.norm(p[:2] - np.array([0.6, 0])), 0.1)


if __name__ == "__main__":
    unittest.main()
