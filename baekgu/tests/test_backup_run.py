import hashlib
import importlib.util
from pathlib import Path
import subprocess
import tarfile
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "tools/backup_run.py"
spec = importlib.util.spec_from_file_location("backup_run", SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

class BackupTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.repo = self.root / "repo"
        self.repo.mkdir()
        subprocess.run(["git", "init", "-q", str(self.repo)], check=True)
        subprocess.run(["git", "-C", str(self.repo), "-c", "user.name=test", "-c",
                        "user.email=test@example.invalid", "commit", "--allow-empty", "-qm", "base"], check=True)
        self.run = self.repo / "isaac_lab/runs/yertle_flat/test-run"
        self.run.mkdir(parents=True)
        (self.run / "model_0.pt").write_bytes(b"fake checkpoint")
        (self.run / "params").mkdir()
        (self.run / "params/env.yaml").write_text("test: true")
        (self.repo / "isaac_lab/flat_env_cfg.py").write_text("# test config")
        self.out = self.root / "private"

    def test_archive_and_checksum(self):
        archive, checksum = mod.backup(self.repo, self.run, self.out)
        self.assertEqual(hashlib.sha256(archive.read_bytes()).hexdigest(), checksum.read_text().split()[0])
        with tarfile.open(archive) as tar:
            self.assertEqual(tar.extractfile("run/model_0.pt").read(), b"fake checkpoint")
            self.assertIn("provenance/manifest.json", tar.getnames())
            self.assertIn("source/isaac_lab/flat_env_cfg.py", tar.getnames())
        self.assertTrue((self.run / "model_0.pt").exists())

    def test_reject_inside_repo(self):
        with self.assertRaises(ValueError):
            mod.backup(self.repo, self.run, self.repo / "archive")

    def test_reject_missing_checkpoint(self):
        (self.run / "model_0.pt").unlink()
        with self.assertRaises(ValueError):
            mod.backup(self.repo, self.run, self.out)

    def test_reject_outside_run(self):
        with self.assertRaises(ValueError):
            mod.backup(self.repo, self.repo, self.out)

if __name__ == "__main__":
    unittest.main()
