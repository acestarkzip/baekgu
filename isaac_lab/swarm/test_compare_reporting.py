"""Offline checks for optional episode recording, without Isaac Lab or torch."""
import importlib.util
import sys
import types
import unittest
from unittest import mock
from pathlib import Path


def load_learn():
    package = types.ModuleType("swarm_test")
    package.__path__ = [str(Path(__file__).parent)]
    core = types.ModuleType("swarm_test.swarm_core")
    core.report = lambda name, rows, cfg: {"case": name, "episodes": len(rows)}
    modules = {"swarm_test": package, "swarm_test.swarm_core": core, "torch": types.ModuleType("torch")}
    with mock.patch.dict(sys.modules, modules):
        spec = importlib.util.spec_from_file_location("swarm_test.learn", Path(__file__).with_name("learn.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


class CompareReportingTest(unittest.TestCase):
    def setUp(self):
        self.learn = load_learn()
        self.cfg = types.SimpleNamespace(loss_at=None)
        self.env = types.SimpleNamespace(unwrapped=types.SimpleNamespace(task=types.SimpleNamespace(cfg=self.cfg)))
        self.source = [{"world": 0, "fall": False, "gap_rmse": 0.12},
                       {"world": 1, "fall": True, "gap_rmse": 0.31}]
        self.learn.play = lambda env, act, seed: self.source

    def test_capture_identifies_controller_scenario_seed_and_does_not_change_source(self):
        captured = []
        report = self.learn.compare(self.env, {"rule Isaac": object(), "IPPO": object()}, [501, 502],
                                    episode_rows=captured)
        self.assertEqual(len(report), 8)
        self.assertEqual(len(captured), 16)
        self.assertEqual({r["controller"] for r in captured}, {"rule Isaac", "IPPO"})
        self.assertEqual({r["scenario"] for r in captured}, {"follow", "messages lost"})
        self.assertEqual({r["seed"] for r in captured}, {501, 502})
        self.assertEqual({r["world"] for r in captured}, {0, 1})
        self.assertNotIn("controller", self.source[0])
        self.assertIsNone(self.cfg.loss_at)

    def test_original_call_keeps_aggregate_output(self):
        report = self.learn.compare(self.env, {"rule": object()}, [501])
        self.assertEqual([(r["case"], r["episodes"]) for r in report],
                         [("rule, follow", 2), ("rule, messages lost", 2)])
        self.assertIsNone(self.cfg.loss_at)


if __name__ == "__main__":
    unittest.main()
