"""Offline tests for crawl_gait.py: python3 test_crawl_gait.py"""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crawl_gait import (BACK, FORWARD, JOINTS, PERIOD, CrawlController, crawl_limits, crawl_pose,  # noqa: E402
                        limit_command)
from servo_map import AXES, LEGS, STANCE, WORK_RANGE, Cal, ServoMap, clamp_targets, joint_axis  # noqa: E402

DT = 0.02
Q0 = [STANCE[a] for a in AXES] * 4


def steps(seconds):
    return range(int(round(seconds / DT)))


class T(unittest.TestCase):
    def assert_in_range(self, q, tol=0.0):
        for name, x in zip(JOINTS, q):
            lo, hi = WORK_RANGE[joint_axis(name)]
            self.assertTrue(lo - tol <= x <= hi + tol, (name, x))

    def test_constant_command_is_the_reference_crawl(self):
        for cmd, order in (((0.1, 0, 0), FORWARD), ((-0.1, 0, 0), BACK), ((0, 0, 0.3), FORWARD)):
            c = CrawlController()
            for k in steps(3 * PERIOD):
                t, ramp = k * DT, min(1.0, k * DT / PERIOD)
                want = crawl_pose(t / PERIOD, cmd[0] * ramp, cmd[2] * ramp, ramp, order)
                for a, b in zip(c.step(cmd), want):
                    self.assertAlmostEqual(a, b, places=9)

    def test_command_budget(self):
        self.assertEqual(limit_command((0.3, 0.15, 0.0)), (0.1, 0.0))          # phone full stick, vy ignored
        vx, wz = limit_command((0.1, 0.0, -0.3))
        self.assertAlmostEqual(vx, 0.05)
        self.assertAlmostEqual(wz, -0.15)
        self.assertEqual(limit_command((0.004, 0.0, 0.0)), (0.0, 0.0))
        self.assertEqual(limit_command((float("nan"), 0.0, 0.0)), (0.0, 0.0))
        lim = crawl_limits()
        self.assertEqual((lim.vx, lim.vy, lim.wz), ((-0.1, 0.1), (0.0, 0.0), (-0.3, 0.3)))

    def test_release_ends_on_four_feet(self):
        c = CrawlController()
        stand = crawl_pose(0, 0, 0, 0)
        self.assertTrue(c.feet_down)
        for k in steps(5.3):
            c.step((0.1, 0, 0.1))
        self.assertFalse(c.feet_down)
        for n in steps(PERIOD + 0.1):
            c.step((0, 0, 0))
            if c.feet_down:
                break
        self.assertTrue(c.feet_down)
        self.assertLessEqual(n * DT, PERIOD + 0.05)
        for a, b in zip(c.step((0, 0, 0)), stand):
            self.assertAlmostEqual(a, b, places=9)

    def test_reversal_stops_first(self):
        c = CrawlController()
        for _ in steps(4):
            c.step((0.1, 0, 0))
        seen = []
        for _ in steps(4):
            c.step((-0.1, 0, 0))
            seen.append((c.order, round(c.vx, 6)))
        first_back = next(k for k, (o, _) in enumerate(seen) if o == BACK)
        self.assertTrue(all(vx >= 0 for _, vx in seen[:first_back]))            # never strides back in the forward order
        self.assertEqual(seen[-1], (BACK, -0.1))

    def test_random_commands_stay_in_range_and_smooth(self):
        rng, c = random.Random(3), CrawlController()
        sm = ServoMap({(leg, a): Cal(2048, 1, STANCE[a]) for leg in LEGS for a in AXES})
        last = c.step((0, 0, 0))
        for _ in range(150):
            cmd = (rng.uniform(-0.1, 0.1), 0.0, rng.uniform(-0.3, 0.3))
            for _ in range(rng.randrange(1, 90)):
                q = c.step(cmd)
                self.assert_in_range(q)
                self.assertLess(max(abs(a - b) for a, b in zip(q, last)), 0.12)   # rad per 20 ms step
                last = q
            targets, cut = clamp_targets(dict(zip(JOINTS, q)))
            self.assertFalse(cut)
            sm.to_counts(targets)                                                  # inside linkage table and counts

    def test_start_from_measured_pose(self):
        c = CrawlController()
        c.start_from(Q0)
        path = [Q0] + [c.step((0.1, 0, 0)) for _ in steps(CrawlController.START_S)]   # joystick held: still waits
        self.assertLess(max(abs(a - b) for p, r in zip(path, path[1:]) for a, b in zip(p, r)), 0.012)
        for a, b in zip(path[-1], crawl_pose(0, 0, 0, 0)):
            self.assertAlmostEqual(a, b, places=9)
        self.assertTrue(c.feet_down)
        for bad in (Q0[:3], Q0[:11] + [math.nan]):
            with self.assertRaises(ValueError):
                c.start_from(bad)

    def test_joint_names_match_the_robot(self):
        self.assertEqual(set(JOINTS), {f"{leg}_{'shin' if a == 'knee' else a}" for leg in LEGS for a in AXES})


if __name__ == "__main__":
    unittest.main(verbosity=1)
