"""The formation task without a simulator: python3 test_swarm_core.py"""
import math
import sys
import unittest
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import types  # noqa: E402

_p = types.ModuleType("isaac_lab")                      # without isaac_lab/__init__.py, which needs gymnasium
_p.__path__ = [str(Path(__file__).resolve().parents[1])]
sys.modules.setdefault("isaac_lab", _p)
from isaac_lab.swarm import swarm_core as core  # noqa: E402

QUIET = dict(drop=0.0, outage=0.0, pos_noise=0.0, yaw_noise=0.0)


def task(n=1, poses=((0, 0, 0), (-0.8, 0, 0)), **kw):
    t = core.SwarmTask(core.TaskCfg(**{**QUIET, **kw}), n)
    p = torch.tensor(poses, dtype=torch.float32).expand(n, -1, -1).clone()
    t.reset(torch.arange(n), p)
    return t, p


def stay(t, p, down=False):
    return t.advance(p, torch.zeros_like(p), torch.full(p.shape[:2], down))


class Test(unittest.TestCase):
    def test_clearance(self):
        a, half = torch.tensor([0.0, 0, 0]), (0.2, 0.13)
        gap = lambda x, y, yaw: float(core.clearance(a, torch.tensor([x, y, yaw]), half))  # noqa: E731
        self.assertAlmostEqual(gap(0.8, 0, 0), 0.4, 5)
        self.assertAlmostEqual(gap(0, 0.5, 0), 0.24, 5)
        self.assertAlmostEqual(gap(0.8, 0, math.pi / 2), 0.47, 5)
        self.assertLess(gap(0.3, 0.1, 0.4), 0)

    def test_slot_and_rule(self):
        t, _ = task(poses=((1.0, 2.0, math.pi / 2), (1.0, 1.0, math.pi / 2)))      # facing +y, 0.2 m too far back
        o = t.observe()
        self.assertTrue(torch.allclose(o[0, 1, :4], torch.tensor([0.2, 0, 0, 1]), atol=1e-5))
        self.assertTrue(torch.allclose(o[0, 1, 7:9], torch.tensor([1.0, 0]), atol=1e-5))
        cmd = t.command(core.rule(o))
        self.assertAlmostEqual(float(cmd[0, 1, 0]), 0.16, 4)
        self.assertLess(float(cmd[0, 1, 1:].abs().max()), 1e-5)

    def test_slot_swings_when_the_leader_turns(self):
        t, _ = task()
        t.heard[0, 1, 5] = 0.2                              # neighbour turns left at 0.2 rad/s
        side = core.rule(t.observe(), swing=0.8) - core.rule(t.observe())
        self.assertAlmostEqual(float(side[0, 1, 1]) * core.HIGH[1], -0.16, 5)       # the slot 0.8 m behind goes right
        self.assertEqual(float(side[0, 0].abs().max()), 0)

    def test_gains_per_world(self):
        t, _ = task(n=3)
        t.pose[:, 1, 0] -= 0.1
        t.heard[:, 1, 5] = 0.2
        o, g = t.observe(), dict(pull=[0.5, 0.8, 1.2], turn_pull=[0.5, 1, 2], swing=[0.0, 0.4, 0.8], feed=[1.0, 0.5, 1.0])
        many = core.rule(o, **{k: torch.tensor(v).unsqueeze(1) for k, v in g.items()})
        for i in range(3):
            self.assertTrue(torch.allclose(many[i], core.rule(o[i:i + 1], **{k: v[i] for k, v in g.items()})[0]))

    def test_command_limits(self):
        t, _ = task()
        for a, want in ((9.0, core.HIGH), (-9.0, core.LOW)):
            self.assertTrue(torch.allclose(t.command(torch.full((1, 2, 3), a)), torch.tensor(want).expand(1, 2, 3)))

    def test_stop_without_messages(self):
        t, p = task(loss_at=1.0, seconds=2.0)
        stopped = None
        for _ in range(20):
            cmd = t.command(torch.ones(1, 2, 3))
            if stopped is None and float(cmd.abs().max()) == 0:
                stopped = float(t.t)
            _, failed, over = stay(t, p)
        self.assertAlmostEqual(stopped, 1.2, 4)             # last message at 0.9 s, 0.3 s old at 1.2 s
        self.assertTrue(bool(over) and not bool(failed))
        self.assertTrue(core.safe_stop(t.finished[0], t.cfg))
        self.assertAlmostEqual(t.finished[0]["stop_time"], 0.3, 4)
        self.assertEqual(t.finished[0]["moved_after_stop"], 0)

    def test_moving_after_the_stop(self):
        t, p = task(poses=((5.0, 0, 0), (4.2, 0, 0)), loss_at=0.5, seconds=2.0)
        for k in range(20):
            stay(t, p + torch.tensor([0.02 * max(0, k - 9), 0, 0]))
        self.assertAlmostEqual(t.finished[0]["moved_after_stop"], 0.2, 4)
        self.assertFalse(core.safe_stop(t.finished[0], t.cfg))
        t, p = task(poses=((5.0, 0, 0), (4.2, 0, 0)), loss_at=1.0)
        stay(t, p, down=True)                               # fell before the stop: no distance (was 5 m from the origin)
        self.assertIsNone(t.finished[0]["moved_after_stop"])
        self.assertEqual(t.finished[0]["who"], ["baekgu", "hwanggu"])
        core.report("fell first", t.finished, t.cfg)

    def test_message_comes_back(self):
        t, p = task()
        t.age[:] = 0.5
        self.assertEqual(float(t.command(torch.ones(1, 2, 3)).abs().max()), 0)
        stay(t, p)
        self.assertGreater(float(t.command(torch.ones(1, 2, 3)).abs().max()), 0)

    def test_collision_fall_and_time(self):
        t, p = task(seconds=1.0)
        close = p.clone()
        close[0, 1, 0] = -0.3
        r, failed, _ = stay(t, close)
        self.assertTrue(bool(failed) and t.finished[-1]["collision"] and not t.finished[-1]["fall"] and float(r.max()) < -4)
        t, p = task()
        _, failed, _ = stay(t, p, down=True)
        self.assertTrue(bool(failed) and t.finished[-1]["fall"] and not core.success(t.finished[-1], t.cfg))

    def test_score(self):
        t, p = task(poses=((0, 0, 0), (-1.0, 0, 0)), seconds=10.0, ref_speed=(0.0, 0.0), ref_yaw_rate=0.0)
        for _ in range(100):
            stay(t, p)
        row = t.finished[0]
        self.assertAlmostEqual(row["gap_rmse"], 0.2, 4)
        self.assertAlmostEqual(row["leader_rmse"], 0.0, 4)
        t.cfg.max_rmse = 0.19
        self.assertFalse(core.success(row, t.cfg))

    def test_first_episode_only(self):
        rows = [dict(world=1, k=1), dict(world=0, k=2), dict(world=1, k=3)]
        self.assertEqual([r["k"] for r in core.first_episodes(rows, 2)], [2, 1])

    def test_rule_with_point_robots(self):
        try:
            from isaac_lab.swarm.kinematic import KinematicSwarm
            from isaac_lab.swarm.learn import compare
            import gymnasium  # noqa: F401
        except ImportError:
            self.skipTest("gymnasium is not installed")
        for robots in (2, 3):
            env = KinematicSwarm(core.TaskCfg(robots=robots), 20)
            for row in compare(env, {"tuned": core.rule_tuned}, [1]):
                self.assertEqual(row["ok"], 20, row)
            for row in compare(env, dict(rule=core.rule), [1]):
                self.assertEqual(row["collisions"], 0, row)
                if robots == 2:                             # with three the untuned rule misses the 0.20 m gate now and then
                    self.assertEqual(row["ok"], 20, row)


if __name__ == "__main__":
    unittest.main()
