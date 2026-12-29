"""Offline tests of the simulated follower's message-time watchdog."""
import math
import unittest
from swarm_core import Sample, follower_command


class FollowerTest(unittest.TestCase):
    def test_missing_and_stale_poses_stop(self):
        self.assertEqual(follower_command(2.0, None, Sample(0, 2.0)), (0.0, "missing_pose"))
        self.assertEqual(follower_command(2.31, Sample(1, 2.0), Sample(0, 2.31)), (0.0, "stale_pose"))

    def test_out_of_order_and_invalid_stop(self):
        self.assertEqual(follower_command(1.0, Sample(1, 2.0), Sample(0, 1.0)), (0.0, "stale_pose"))
        self.assertEqual(follower_command(1.0, Sample(math.nan, 1.0), Sample(0, 1.0)), (0.0, "invalid_pose"))

    def test_gap_and_bounded_speed(self):
        self.assertEqual(follower_command(1.0, Sample(0.59, 1), Sample(0, 1)), (0.0, "too_close"))
        self.assertEqual(follower_command(1.0, Sample(0.8, 1), Sample(0, 1)), (0.06, "follow"))
        self.assertEqual(follower_command(1.0, Sample(10, 1), Sample(0, 1)), (0.1, "follow"))


if __name__ == "__main__":
    unittest.main()
