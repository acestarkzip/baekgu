"""Offline tests: no physics or hardware. CPU synthetic train/export if torch installed."""
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import bc


class TestBC(unittest.TestCase):
    def test_split_and_observation(self):
        split = bc.split_episodes(50, 17)
        self.assertEqual([len(split[k]) for k in ("train", "val", "test")], [35, 7, 8])
        self.assertEqual(sorted(np.concatenate(list(split.values())).tolist()), list(range(50)))
        z3, z12 = np.zeros(3), np.zeros(12)
        y = bc.features(z3, z3, z3, z12, z12, z12, z3, 0.1)
        self.assertEqual(y.shape, (51,))
        self.assertTrue(np.isfinite(y).all())
        with self.assertRaises(ValueError):
            bc.features(z3, z3, z3, z12, z12, z12, z3, float("nan"))

    def test_commands_and_private_output(self):
        np.testing.assert_allclose(bc.command("forward", 0.5), [0, 0, 0])
        np.testing.assert_allclose(bc.command("forward", 3), [.1, 0, 0])
        np.testing.assert_allclose(bc.command("mixed", 9), [-.1, 0, 0])
        with self.assertRaises(ValueError):
            bc.private_dir(bc.ROOT / "do-not-create")
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "run"
            bc.private_dir(target)
            with self.assertRaises(FileExistsError):
                bc.private_dir(target)

    def dataset(self, folder, leak=False):
        rng = np.random.default_rng(0)
        n, steps = 10, 8
        ep = np.repeat(np.arange(n), steps)
        x = rng.normal(size=(n * steps, 51)).astype(np.float32)
        y = (0.1 * x[:, :12]).astype(np.float32)
        splits = bc.split_episodes(n, 5)
        if leak:
            splits["test"][0] = splits["train"][0]
        path = folder / "dataset.npz"
        np.savez(path, x=x, y=y, episode=ep, timestamp_s=np.tile(np.arange(steps) * bc.DT, n),
                 case=ep % len(bc.CASES), fall=np.zeros(n * steps, bool),
                 **{f"split_{k}": v for k, v in splits.items()})
        bc.write_json(folder / "manifest.json", dict(schema=bc.SCHEMA, dataset_sha256=bc.digest(path),
            source="crawl", expert_hash=None, leg="v03", servo="servo", collection_seed=100, episodes=n))

    def test_dataset_split_and_hash(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            self.dataset(folder)
            _, data, masks = bc.load_dataset(folder)
            self.assertEqual(sum(int(m.sum()) for m in masks.values()), len(data["x"]))
            self.dataset(folder, leak=True)
            with self.assertRaisesRegex(ValueError, "leaking"):
                bc.load_dataset(folder)
            self.dataset(folder)
            with (folder / "dataset.npz").open("ab") as f:
                f.write(b"changed")
            with self.assertRaisesRegex(ValueError, "hash"):
                bc.load_dataset(folder)

    @unittest.skipUnless(importlib.util.find_spec("torch"), "torch not installed")
    def test_cpu_train_and_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            self.dataset(folder)
            args = SimpleNamespace(data=folder, out=folder / "model", seed=0, device="cpu", epochs=2, batch=16)
            with patch.object(bc, "provenance", return_value={"synthetic_test": True}):
                bc.train(args)
            m = bc.NumpyBC(args.out)
            self.assertEqual(m(np.zeros(51)).shape, (12,))
            report = json.loads((args.out / "train_report.json").read_text())
            self.assertLessEqual(report["parity_max_abs_rad"], 1e-4)
            self.assertTrue(np.isfinite(report["test_mse_rad2"]))
            with self.assertRaisesRegex(ValueError, "overlap"):
                bc.evaluate(SimpleNamespace(model=args.out, policy=None, episodes_per_case=1, seed=100))


if __name__ == "__main__":
    unittest.main()
