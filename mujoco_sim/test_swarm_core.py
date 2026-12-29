"""Offline tests of the simulated follower's message-time watchdog."""
import math
import unittest
from swarm_core import ClockProgressWatchdog, Sample, follower_command, guarded_follower_command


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


class ClockWatchdogTest(unittest.TestCase):
    def test_missing_clock_and_timeout(self):
        w = ClockProgressWatchdog(timeout=0.30)
        self.assertFalse(w.healthy(10.0))
        self.assertTrue(w.observe(0.0, 10.0))
        self.assertTrue(w.healthy(10.29))
        self.assertFalse(w.healthy(10.31))

    def test_duplicate_does_not_refresh_and_timeout_latches(self):
        w = ClockProgressWatchdog()
        w.observe(1.0, 0.0)
        self.assertFalse(w.observe(1.0, 0.25))
        self.assertFalse(w.healthy(0.31))
        self.assertFalse(w.observe(1.02, 0.32))
        self.assertFalse(w.healthy(0.32))
        fresh = ClockProgressWatchdog()
        self.assertTrue(fresh.observe(1.02, 0.32))
        self.assertTrue(fresh.healthy(0.32))

    def test_backwards_clock_latches_until_explicit_reset(self):
        w = ClockProgressWatchdog()
        w.observe(2.0, 0.0)
        self.assertFalse(w.observe(1.0, 0.1))
        self.assertFalse(w.observe(3.0, 0.2))
        self.assertFalse(w.healthy(0.2))
        fresh = ClockProgressWatchdog()
        self.assertTrue(fresh.observe(1.0, 0.2))
        self.assertTrue(fresh.healthy(0.2))

    def test_invalid_inputs_fail_closed(self):
        w = ClockProgressWatchdog()
        self.assertFalse(w.observe(float('nan'), 0.0))
        self.assertFalse(w.healthy(0.1))
        self.assertFalse(ClockProgressWatchdog().healthy(float('nan')))
        with self.assertRaises(ValueError):
            ClockProgressWatchdog(timeout=0)

    def test_guard_commands_zero_for_frozen_clock_even_with_fresh_pose(self):
        w = ClockProgressWatchdog()
        w.observe(10.0, 100.0)
        leader, follower = Sample(1.2, 10.0), Sample(0.0, 10.0)
        self.assertEqual(guarded_follower_command(True, w, 100.1, 10.0, leader, follower),
                         (0.1, "follow"))
        self.assertEqual(guarded_follower_command(True, w, 100.31, 10.0, leader, follower),
                         (0.0, "stale_clock"))
        self.assertEqual(guarded_follower_command(False, w, 100.32, 10.0, leader, follower),
                         (0.0, "stand"))


if __name__ == "__main__":
    unittest.main()
