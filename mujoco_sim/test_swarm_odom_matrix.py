"""Offline checks of sampled aggregation; no simulator execution."""
import csv
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock
from swarm_odom_matrix import main, summarize


def row(t, leader, follower, speed, mode="follow"):
    return {"sim_time_s": str(t), "leader_oracle_x_m": str(leader),
            "follower_oracle_x_m": str(follower), "follower_cmd_mps": str(speed), "mode": mode}


class SummaryTest(unittest.TestCase):
    def setUp(self):
        self.result = {"smoke_pass": False, "fault_exercised": True, "cross_contact_physics_steps": 1,
                       "min_base_center_distance_m": 0.7, "min_body_height_m": {"a": .24, "b": .22},
                       "follower_forward_m": .2, "first_zero_mode": "stale_pose", "final_mode": "stale_clock",
                       "first_stale_wall_after_fault_s": .3}

    def test_comparison_only_uses_common_follow_samples(self):
        candidate = {3.0: row(3, .5, -.3, .09), 4.0: row(4, .5, -.2, .08),
                     11.0: row(11, .5, -.3, 0, "stale_pose")}
        baseline = {3.0: row(3, .5, -.3, .10), 4.0: row(4, .5, -.2, .07, "stand")}
        report = summarize({"name": "test"}, self.result, candidate, baseline)
        self.assertFalse(report["smoke_pass"])
        self.assertEqual(report["contact_physics_steps"], 1)
        self.assertEqual(report["recorded_follow_samples"], 2)
        self.assertEqual(report["paired_recorded_samples"], 1)
        self.assertAlmostEqual(report["command_abs_diff_mean_mps"], .01)
        self.assertAlmostEqual(report["true_x_gap_rmse_from_goal_m"], (0.01 / 2) ** .5)

    def test_no_follow_does_not_imply_zero_error(self):
        report = summarize({}, self.result, {4.0: row(4, .5, -.3, 0, "stand")}, {})
        self.assertEqual(report["recorded_follow_samples"], 0)
        self.assertIsNone(report["true_x_gap_rmse_from_goal_m"])
        self.assertIsNone(report["command_abs_diff_max_mps"])

    def test_matrix_retains_scenario_failures_and_seed_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            world = root / "world.xml"
            world.write_text("synthetic world")
            import hashlib
            digest = hashlib.sha256(world.read_bytes()).hexdigest()
            count = []

            def fake_run(cmd, **kwargs):
                def arg(flag):
                    return cmd[cmd.index(flag) + 1]
                dest = Path(arg("--out"))
                dest.mkdir()
                count.append(cmd)
                fail = len(count) == 1
                result = dict(self.result, smoke_pass=not fail, world_sha256=digest,
                              fault=arg("--fault"), initial_gap_m=float(arg("--initial-gap")))
                if "--sensor-seed" in cmd:
                    seed = int(arg("--sensor-seed"))
                    result["sensor_seeds"] = {"baekgu": seed, "hwanggu": seed + 1}
                (dest / "result.json").write_text(json.dumps(result))
                sample = row(3, .5, -.3, .09)
                with (dest / "trajectory.csv").open("w", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(sample))
                    writer.writeheader()
                    writer.writerow(sample)
                return mock.Mock(returncode=1 if fail else 0)

            argv = ["matrix", "--world", str(world), "--out", str(root / "results")]
            with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "215", "ROS_LOCALHOST_ONLY": "1"}), \
                 mock.patch("sys.argv", argv), mock.patch("swarm_odom_matrix.subprocess.run", side_effect=fake_run), \
                 mock.patch("builtins.print"):
                self.assertEqual(main(), 0)
            report = json.loads((root / "results" / "summary.json").read_text())
            self.assertEqual(len(report["trials"]), 15)
            self.assertFalse(report["trials"][0]["smoke_pass"])
            self.assertEqual(sum(t["case"]["fault"] == "clock" for t in report["trials"]), 3)
            self.assertEqual({t["case"]["sensor_seed"] for t in report["trials"] if t["case"]["sensor_seed"] is not None}, {10, 20, 30})


if __name__ == "__main__":
    unittest.main()
