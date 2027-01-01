"""Offline evidence checks. No GPU, robot or policy needed."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from export_results import extract
from motion import motion
from reference import commands, linkage, servo_profile, w

HERE = Path(__file__).resolve().parent


class Evidence(unittest.TestCase):
    def test_recorded_runs(self):
        with (HERE / "results.csv").open() as f:
            rows = list(csv.DictReader(f))
        index = {r["job"]: r for r in rows}
        self.assertEqual(len(rows), len(index))
        for row in rows:
            self.assertEqual(float(row["seconds"]), 14)
            self.assertGreaterEqual(int(row["min_free_mib"]), 500)
            for key in ["falls", "joint_out", "coupling_out", "overload"]:
                self.assertTrue(0 <= int(row[key]) <= int(row["n"]))
            if row["both"]:
                self.assertEqual(int(row["both"]), sum(int(row[k]) for k in ("link_first", "same_ms", "fall_first")))
        for key in ["final50k", "eve-confirm2800-0", "eve-confirm2900-0"]:
            r = index[key]
            self.assertEqual(int(r["n"]), 50000)
            self.assertGreaterEqual(float(r["mean_cm"]), 24)
            self.assertTrue(all(int(r[k]) == 0 for k in ["falls", "joint_out", "coupling_out", "overload"]))
        for seed in ("150000", "170000"):
            self.assertEqual(
                len([r for r in rows if r["seed"] == seed and r["n"] == "16384" and r["mass"] == "2.9"]), 1
            )
        extra = index["eve-margin2"]
        self.assertEqual((extra["peak_seed"], extra["peak_joint"], extra["overload"]), ("302910", "lb_shin", "1"))
        self.assertEqual(index["eve-margin4"]["overload"], "0")
        a = index["eve-base"]
        self.assertEqual(
            [int(a[k]) for k in ("falls", "coupling_out", "overload", "link_first", "same_ms", "fall_first")],
            [102, 108, 30, 34, 2, 65],
        )
        self.assertFalse(
            any(
                float(r["mean_cm"]) >= 24
                and all(int(r[k]) == 0 for k in ("falls", "overload", "coupling_out", "joint_out"))
                for r in rows
                if r["mass"] == "3.0"
            )
        )

    def test_reject_partial(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            monitor = folder / "monitor.json"
            monitor.write_text(json.dumps(dict(state="thermal")))
            self.assertIsNone(extract(folder))
            monitor.write_text(json.dumps(dict(state="done", min_free=900)))
            (folder / "result.json").write_text(json.dumps(dict(seconds=14, speed=0.033, n=8192, seed=7)))
            (folder / "samples.csv").write_text("seed\n7\n")
            with self.assertRaises(ValueError):
                extract(folder)

    def test_acceleration_units(self):
        import torch

        _, targets = commands()
        accel = np.random.default_rng(9000).uniform(43, 51, 12)
        dt = 0.001
        ref, vel = targets[0], np.zeros(12)
        sp, v, dv = torch.tensor(ref), torch.tensor(vel), torch.tensor(accel * dt)
        for goal in targets:
            ref, vel = w.profile(ref, vel, goal, accel, dt)
            sp, v = servo_profile(sp, v, torch.tensor(goal), dv, dt)
            np.testing.assert_allclose(sp.numpy(), ref, atol=1e-8)
            np.testing.assert_allclose(v.numpy(), vel, atol=1e-8)

    def test_targets_and_linkage(self):
        import torch

        q, u = commands()
        a, b, cut = motion("forward", 0.033, 0.235, 14, 0.012)
        np.testing.assert_allclose(a, q)
        np.testing.assert_allclose(b, u)
        self.assertEqual(cut, 0.0)
        t, k = q[:, w.T], q[:, w.N]
        c, slope = linkage(torch.tensor(t), torch.tensor(k))
        np.testing.assert_allclose(c.numpy(), u[:, w.N], atol=1e-8)
        np.testing.assert_allclose(slope.numpy(), w.slopes(t, k)[1], atol=1e-7)
        for name in ("reverse", "cw", "ccw", "left", "right", "hold", "stop"):
            self.assertLess(motion(name, 0.033, 0.235, 14, 0.012)[2], 1e-5)


if __name__ == "__main__":
    unittest.main()
