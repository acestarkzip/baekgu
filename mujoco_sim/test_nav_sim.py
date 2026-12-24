#!/usr/bin/env python3
"""Offline tests of the room, the lidar, the leg odometry and the stop path. No ROS, no policy file, no hardware."""
import math
import sys
import unittest

import numpy as np

try:
    import mujoco  # noqa: F401
except ImportError:
    print("SKIPPED: pip install mujoco")
    sys.exit(0)

import nav_sim as ns  # noqa: E402


def run(sim, seconds, cmd=(0, 0, 0)):
    scan = None
    for _ in range(round(seconds / ns.DT)):
        got = sim.step(cmd)
        scan = scan if got is None else got
    return scan


class Lidar(unittest.TestCase):
    def test_sees_a_wall_where_it_is_and_never_the_robot(self):
        s = ns.NavSim(boxes=((2.05, 0, 0.05, 3.0),), random=False)           # one wall, its face 2 m ahead
        scan = run(s, 1.0)
        x, y, yaw = s.truth
        self.assertAlmostEqual(scan[ns.BEAMS // 2], (2.0 - x) / math.cos(yaw), delta=0.05)      # straight ahead
        self.assertAlmostEqual(scan[ns.BEAMS // 2 + 45], 2.0 * math.sqrt(2), delta=0.1)         # 45 degrees to the left
        self.assertTrue(np.isinf(scan[0]))                                                      # behind: nothing
        self.assertGreater(scan.min(), 1.0)                                                     # not its own legs or shell

    def test_ten_turns_per_second(self):
        s = ns.NavSim(boxes=())
        self.assertEqual(sum(s.step((0, 0, 0)) is not None for _ in range(50)), 10)


class Odometry(unittest.TestCase):
    def test_standing_does_not_drift(self):
        s = ns.NavSim(boxes=(), seed=3)
        run(s, 6)
        self.assertLess(math.hypot(s.odom.x - s.truth[0], s.odom.y - s.truth[1]), 0.02)
        self.assertAlmostEqual(s.odom.bias, s.bias, delta=0.0007)

    def test_walk_forward_is_measured(self):
        s = ns.NavSim(boxes=(), seed=1)
        run(s, 6)
        run(s, 20, (0.1, 0, 0))
        self.assertEqual(s.falls, 0)
        self.assertGreater(s.truth[0], 1.2)
        self.assertLess(math.hypot(s.odom.x - s.truth[0], s.odom.y - s.truth[1]), 0.15 * s.truth[0])
        self.assertLess(abs(ns.angle(s.odom.yaw - s.truth[2])), math.radians(4))


class Stop(unittest.TestCase):
    def test_stop_sits_down_ignores_commands_and_resume_stands_up(self):
        s = ns.NavSim(boxes=())
        run(s, 3)
        run(s, 3, (0.1, 0, 0))
        s.stop = True
        run(s, 5, (0.1, 0, 0))
        self.assertEqual(s.state, ns.STOP)
        self.assertLess(s.robot.pose()[3], 0.23)
        x = s.truth[0]
        s.stop = False
        run(s, 2, (0.1, 0, 0))                                               # the stop stays until a person clears it
        self.assertAlmostEqual(s.truth[0], x, delta=0.02)
        s.resume()
        run(s, 6, (0.1, 0, 0))
        self.assertGreater(s.robot.pose()[3], 0.23)
        self.assertGreater(s.truth[0], x + 0.1)
        self.assertEqual(s.falls, 0)


if __name__ == "__main__":
    unittest.main()
