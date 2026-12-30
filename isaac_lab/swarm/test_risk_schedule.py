"""Run with python isaac_lab/swarm/test_risk_schedule.py."""
import sys
import tempfile
import types
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
package = types.ModuleType("isaac_lab")  # skip Gym registration during offline tests
package.__path__ = [str(Path(__file__).resolve().parents[1])]
sys.modules.setdefault("isaac_lab", package)
from isaac_lab.swarm import risk_schedule as plan


class TestSchedule(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        out = patch.object(plan, "OUT", Path(tmp.name))
        out.start()
        self.addCleanup(out.stop)

    def test_evening(self):
        t = datetime(2027, 1, 6, 16, tzinfo=plan.KST)
        self.assertIsNone(plan.window(t))
        plan.evening("evening-on", t.replace(hour=12), plan.FINISH)
        self.assertIsNone(plan.window(t.replace(hour=15)))
        self.assertEqual(plan.window(t), ("evening", t.replace(hour=22)))
        self.assertEqual(plan.window(t.replace(hour=21, minute=59))[0], "evening")
        self.assertEqual(plan.window(t.replace(hour=22))[0], "night")
        self.assertIsNone(plan.window(t + timedelta(days=1)))
        plan.evening("evening-off", t, plan.FINISH)
        self.assertIsNone(plan.window(t))
        self.assertEqual(plan.window(t.replace(hour=22))[0], "night")

    def test_no_late_reservation(self):
        for t in (datetime(2027, 1, 1, 21, 58, tzinfo=plan.KST),
                  datetime(2027, 1, 1, 22, tzinfo=plan.KST),
                  datetime(2027, 4, 5, 16, tzinfo=plan.KST)):
            with self.assertRaises(SystemExit):
                plan.evening("evening-on", t, plan.FINISH)
            self.assertFalse(plan.evening_flag(t.date()).exists())

    def test_windows(self):
        for stamp, expected in [
                ("2026-12-30 12:00", "day"), ("2026-12-30 15:59", "day"),
                ("2026-12-30 16:00", None), ("2026-12-30 21:59", None),
                ("2026-12-30 22:00", "night"), ("2027-01-05 08:59", "night"),
                ("2027-01-05 09:00", "day"), ("2027-01-06 09:00", None),
                ("2027-01-06 22:00", "night"), ("2027-04-05 08:59", "night"),
                ("2027-04-05 09:00", None), ("2027-04-05 22:00", None)]:
            t = datetime.fromisoformat(stamp).replace(tzinfo=plan.KST)
            slot = plan.window(t)
            self.assertEqual(slot and slot[0], expected, stamp)
            if slot:
                self.assertGreater(slot[1], t)
                self.assertEqual(slot[1].hour, 16 if expected == "day" else 9)

    def test_cutoff(self):
        with tempfile.TemporaryDirectory() as tmp:
            status = plan.run([sys.executable, "-c", "import time; time.sleep(60)"],
                              Path(tmp), plan.now()+timedelta(seconds=1))
            self.assertEqual(status, "cutoff")

    def test_busy(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(plan, "OUT", Path(tmp)), \
                patch.object(plan.shutil, "disk_usage") as disk, \
                patch.object(plan, "query", side_effect=["7200", "python"]):
            disk.return_value.free = 25 * 2**30
            self.assertIn("GPU busy", plan.ready())

    def test_labels(self):
        import torch
        from isaac_lab.swarm.fall_risk import samples
        rows = [dict(world=i, seconds=0.7, fall=i == 0) for i in range(2)]
        x, y = samples(torch.arange(20).view(10, 2, 1), rows)
        self.assertEqual(x.flatten().tolist(), [0, 1, 2, 3, 4, 5, 6, 8, 10, 12])
        self.assertEqual(y.sum().item(), 5)
        with self.assertRaises(ValueError):
            samples(torch.zeros(10, 2, 1), rows[:1])

    def test_training(self):
        import torch
        from isaac_lab.swarm.fall_risk import fit
        with tempfile.TemporaryDirectory() as tmp:
            data = torch.randn(40, 27), torch.arange(40).remainder(2).float()
            metrics = fit((data[0][10:], data[1][10:]), (data[0][:10], data[1][:10]), 17, Path(tmp))
            self.assertTrue((Path(tmp)/"risk.pt").is_file())
            self.assertEqual(sum(metrics[k] for k in ("tp", "fp", "tn", "fn")), 10)
            missed = fit((data[0], torch.zeros(40)), data, 17, Path(tmp))
            self.assertFalse(missed["trained"])

    def test_rollout(self):
        import torch
        from types import SimpleNamespace as NS
        from isaac_lab.swarm.fall_risk import collect
        from isaac_lab.swarm.swarm_core import TaskCfg

        class Fake:
            num_envs = 4
            possible_agents = ["a", "b", "c"]

            def __init__(self):
                self.unwrapped = self
                self.task = NS(cfg=TaskCfg(robots=3, seconds=1.0), finished=[])
                state = torch.zeros(4, 3)
                data = NS(projected_gravity_b=state, root_ang_vel_b=state, root_lin_vel_b=state)
                self.walkers = [NS(robot=NS(data=data))] * 3

            def reset(self):
                self.obs = {k: torch.zeros(4, 17) for k in self.possible_agents}
                return self.obs, {}

            def step(self, actions):
                if not self.task.finished:
                    self.task.finished.extend(dict(world=i, seconds=1.0, fall=i == 3,
                                                   collision=False, gap_rmse=0.0) for i in range(4))
                return self.obs, {}

        with tempfile.TemporaryDirectory() as tmp:
            (x, y), stats = collect(Fake(), 100, 0.3, Path(tmp), slice(2, 4))
            self.assertEqual(stats["falls"], 1)
            self.assertEqual(stats["worlds"], 2)
            self.assertEqual(x.shape, (16, 27))
            self.assertEqual(int(y.sum()), 5)


    def test_select_speed_and_headroom(self):
        def pilot(n, speed, free, status="done"):
            return dict(worlds=n, worlds_per_s=speed, min_free=free, status=status, pilot=True)
        self.assertEqual(plan.choose([]), (128, True))
        a = pilot(128, 3, 6500)
        b = pilot(256, 5, 3600)
        self.assertEqual(plan.choose([a]), (256, True))
        self.assertEqual(plan.choose([a, b]), (512, True))
        self.assertEqual(plan.choose([a, b, pilot(512, 4, 1600)]), (256, False))
        self.assertEqual(plan.choose([a, b, pilot(512, 8, 900)]), (256, False))
        self.assertEqual(plan.choose([a, b, pilot(512, 0, 900, "failed")]), (256, False))
        self.assertEqual(plan.choose([a, pilot(256, 6, 2000)]), (256, False))
        self.assertEqual(plan.choose([pilot(128, 0, 0, "cutoff")]), (128, True))


    def test_expand_and_fallback(self):
        history = []
        for n in (128, 256, 512, 1024, 2048, 4096):
            self.assertEqual(plan.choose(history), (n, True))
            history.append(dict(worlds=n, worlds_per_s=n, min_free=4000, status="done", pilot=True))
        self.assertEqual(plan.choose(history), (4096, False))
        history[-1]["worlds_per_s"] = 1000
        self.assertEqual(plan.choose(history), (2048, False))
        history[-1]["status"] = "physics_capacity"
        self.assertEqual(plan.choose(history), (2048, False))
        history[3]["min_free"] = 2400
        self.assertEqual(plan.choose(history), (1024, False))

    def test_capacity(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "worker.log"
            log.write_text("PhysX warning: render interval 4")
            self.assertFalse(plan.physics_warning(log))
            log.write_text("PhysX error: PxGpu contact buffer overflow")
            self.assertTrue(plan.physics_warning(log))


if __name__ == "__main__":
    unittest.main()
