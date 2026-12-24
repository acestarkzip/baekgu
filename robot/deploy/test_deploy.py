"""Offline tests for the deploy bridge (no Isaac, no hardware): python3 test_deploy.py"""
import csv
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from policy_runtime import StudentPolicy  # noqa: E402
from servo_map import (AXES, LEGS, STANCE, WORK_RANGE, Cal, K, Linkage, ServoMap, clamp_targets,  # noqa: E402
                       joint_name, load_calibration)

NAMES = [f"{l}_{j}" for l in ("lf", "rf", "lb", "rb") for j in ("shoulder", "thigh", "shin")]
Q0 = [0.0, 0.35, -0.52] * 4


def fake_policy(folder, obs_dim=47, seed=0):
    rng = np.random.default_rng(seed)
    dims = [obs_dim, 16, 16, 12]
    w = {}
    for i in range(3):
        w[f"W{i}"] = rng.normal(0, 0.3, (dims[i + 1], dims[i]))
        w[f"b{i}"] = rng.normal(0, 0.1, dims[i + 1])
    np.savez(Path(folder) / "policy.npz", **w)
    terms = [("base_ang_vel", 3), ("projected_gravity", 3), ("velocity_commands", 3), ("joint_pos", 12),
             ("joint_vel", 12), ("actions", 12), ("gait_phase", 2)]
    meta = {"step_dt": 0.02, "obs_terms": [{"name": n, "dim": d, "scale": None, "clip": None} for n, d in terms],
            "obs_joint_names": NAMES, "action_joint_names": NAMES, "default_joint_pos": Q0,
            "obs_default_joint_pos": Q0, "action_scale": 0.25, "raw_limit": 1.0,
            "clip": [[-0.8, 0.8], [-0.35, 1.57], [-1.57, -0.23]] * 4,
            "trot": {"period": 0.5, "thigh_swing": 0.16, "shin_lift": 0.4, "stand_cmd": 0.05,
                     "legs": ["lf", "rb", "rf", "lb"], "max_amp": 0.25}}
    (Path(folder) / "policy.json").write_text(json.dumps(meta))


def cal_csv(path, blank=None):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["leg", "axis", "serial_id", "reference_q_rad", "reference_encoder_count", "physical_sign"])
        for i, l in enumerate(LEGS):
            for a in AXES:
                n = "" if blank == (l, a) else str(2048 + 10 * i)
                w.writerow([l.upper(), a, "", STANCE[a], n, -1 if l in ("rf", "rb") else 1])


class Runtime(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        fake_policy(self.d)
        self.p = StudentPolicy(self.d)

    def test_standing_reference_is_zero(self):
        th, sh = self.p.ref_offsets(0.13, [0.0, 0.0, 0.0])
        self.assertTrue(np.all(th == 0) and np.all(sh == 0))

    def test_trot_reference(self):
        # t = 0.125 s: phase 0.25, pair lf/rb mid-stance (sweep 0), pair rf/lb mid-swing (full lift)
        th, sh = self.p.ref_offsets(0.125, [0.3, 0.0, 0.0])
        np.testing.assert_allclose(th, [0, 0, 0, 0], atol=1e-12)
        np.testing.assert_allclose(sh, [0, 0, -0.4, -0.4], atol=1e-12)

    def test_observation_layout(self):
        o = self.p.observation([1, 2, 3], [0, 0, -1], [0.3, 0, 0], np.array(Q0) + 0.1, np.zeros(12), 0.125)
        self.assertEqual(o.shape, (47,))
        np.testing.assert_allclose(o[9:21], 0.1)
        np.testing.assert_allclose(o[-2:], [1.0, 0.0], atol=1e-12)   # sin/cos at phase 0.25

    def test_step_clips_and_remembers(self):
        tgt, raw = self.p.step([0, 0, 0], [0, 0, -1], [0.3, 0, 0], Q0, np.zeros(12), 0.0)
        self.assertTrue(np.all(np.abs(tgt - np.array(Q0)) <= 0.25 + 0.25 + 1e-9))
        lo, hi = self.p.clip[:, 0], self.p.clip[:, 1]
        self.assertTrue(np.all((tgt >= lo) & (tgt <= hi)))
        np.testing.assert_array_equal(self.p.last_raw, raw)

    def test_wrong_input_size_refused(self):
        fake_policy(self.d, obs_dim=48)
        with self.assertRaises(ValueError):
            StudentPolicy(self.d)


class Mapping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.link = Linkage()

    def test_stance_maps_to_reference(self):
        self.assertAlmostEqual(float(self.link.motor(0.35, -0.52)) - self.link.m0, 0.0, places=12)
        d = tempfile.mkdtemp()
        cal_csv(Path(d) / "c.csv")
        sm = ServoMap(Path(d) / "c.csv", self.link)
        n = sm.to_counts(dict(zip(NAMES, Q0)))
        self.assertEqual(n["lf_thigh"], 2048)
        self.assertEqual(n["rb_shin"], 2078)

    def test_round_trip(self):
        cal = {(l, a): Cal(2048, 1 if l in ("lf", "lb") else -1, STANCE[a]) for l in LEGS for a in AXES}
        sm = ServoMap(cal, self.link)
        rng = np.random.default_rng(1)
        for _ in range(50):
            q = {}
            for l in LEGS:
                q[joint_name(l, "shoulder")] = rng.uniform(-0.3, 0.3)
                q[joint_name(l, "thigh")] = rng.uniform(0.0, 1.0)
                q[joint_name(l, "knee")] = rng.uniform(-1.2, -0.3)
            back = sm.to_joints(sm.to_counts(q))
            for k in q:   # one count = 1.5 mrad on the servo; knee through the linkage
                self.assertLess(abs(back[k] - q[k]), 0.006, k)

    def test_blank_calibration_refused(self):
        d = tempfile.mkdtemp()
        cal_csv(Path(d) / "c.csv", blank=("rb", "knee"))
        with self.assertRaisesRegex(ValueError, "rb_knee"):
            load_calibration(Path(d) / "c.csv")

    def test_template_refused(self):
        tpl = Path(__file__).resolve().parents[2] / "experiments/gait-c018/linkage/step_c/servo_calibration_template.csv"
        with self.assertRaisesRegex(ValueError, "incomplete"):
            load_calibration(tpl)

    def test_outside_table_refused(self):
        cal = {(l, a): Cal(2048, 1, STANCE[a]) for l in LEGS for a in AXES}
        q = dict(zip(NAMES, Q0))
        q["lf_shin"] = -0.1   # straighter than the knee stop
        with self.assertRaisesRegex(ValueError, "outside the linkage table"):
            ServoMap(cal, self.link).to_counts(q)

    def test_reading_past_table_edge(self):
        """The knee can be pushed past the table; a reading must not raise in the control loop."""
        cal = {(l, a): Cal(2048, 1, STANCE[a]) for l in LEGS for a in AXES}
        sm = ServoMap(cal, self.link)
        n = sm.to_counts(dict(zip(NAMES, Q0)))
        for edge, sign, counts in ((-0.23, 1, 60), (-1.57, -1, 30)):
            m0 = 2048 + K * (float(self.link.motor(0.35, edge)) - self.link.m0)
            last = edge
            for d in range(0, counts, 5):
                q = sm.to_joints({**n, "lf_shin": round(m0) + sign * d})["lf_shin"]
                self.assertLess(abs(q - last), 0.02)                # continuous across the edge
                last = q
            self.assertGreater(sign * (last - edge), 0.04)
            far = sm.to_joints({**n, "lf_shin": round(m0) + sign * 400})
            self.assertTrue(math.isnan(far["lf_shin"]))             # too far: NaN, the supervisor stops
            self.assertFalse(math.isnan(far["rf_shin"]))
        self.assertTrue(math.isnan(sm.to_joints({**n, "lf_thigh": 0})["lf_shin"]))   # thigh outside the table

    def test_clamp_to_working_range(self):
        q = dict(zip(NAMES, Q0))
        self.assertEqual(clamp_targets(q), (q, {}))
        out, cut = clamp_targets({**q, "lf_thigh": 0.76, "rb_shin": -0.27})
        self.assertEqual((out["lf_thigh"], out["rb_shin"]), (WORK_RANGE["thigh"][1], WORK_RANGE["knee"][1]))
        self.assertEqual(set(cut), {"lf_thigh", "rb_shin"})
        with self.assertRaises(ValueError):
            clamp_targets({**q, "lf_thigh": math.nan})

    def test_training_clip_equals_working_range(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "experiments/gait-c018"))
        import apply_joint_range as jr
        self.assertEqual(jr.WORK, {"thigh": WORK_RANGE["thigh"], "shin": WORK_RANGE["knee"]})
        text = "clip = {\n    \".*_shoulder\": (-0.707, 0.707),\n    \".*_thigh\": (-0.253, 1.475),\n    \".*_shin\": (-1.504, -0.294),\n}"
        new = jr.set_clip(text, jr.WORK)
        self.assertIn('".*_thigh": (-0.05, 0.7)', new)
        self.assertIn('".*_shin": (-1.2, -0.3)', new)
        self.assertEqual(jr.set_clip(new, jr.OLD), text)
        with self.assertRaises(ValueError):
            jr.set_clip("no clip here", jr.WORK)

    def test_count_range_refused(self):
        cal = {(l, a): Cal(4090, 1, STANCE[a]) for l in LEGS for a in AXES}
        q = dict(zip(NAMES, Q0))
        q["lf_thigh"] = 0.5
        with self.assertRaisesRegex(ValueError, "outside 0..4095"):
            ServoMap(cal, self.link).to_counts(q)


if __name__ == "__main__":
    unittest.main(verbosity=1)
