"""Unit tests for capture_zero.py (no hardware): python3 test_capture_zero.py"""
import os
import sys
import tempfile
import unittest
from pathlib import Path

import capture_zero as cz
from joints import ALL, BUSES

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))


class T(unittest.TestCase):
    def test_steady(self):
        self.assertEqual(cz.steady_count([2000, 2001, 2002, 2001]), 2001)
        with self.assertRaises(ValueError):
            cz.steady_count([2000, 2010])
        with self.assertRaises(ValueError):
            cz.steady_count([2000, None])

    def test_sign_and_wrap(self):
        self.assertEqual(cz.sign_from(2000, 2100), (1, 100))
        self.assertEqual(cz.sign_from(2000, 1900), (-1, -100))
        self.assertEqual(cz.sign_from(4080, 30), (1, 46))
        for a, b in ((2000, 2010), (2000, 2600)):
            with self.assertRaises(ValueError):
                cz.sign_from(a, b)

    def test_zero_then_sign_feeds_servo_map(self):
        pos = {i: 1500 + 37 * i for i in ALL}
        reads = {n: (lambda i: pos[i]) for n in BUSES}
        d = tempfile.mkdtemp()
        path = os.path.join(d, "cal.csv")
        d2 = cz.STANCES["d2"]
        rows = cz.load(path, d2)
        cz.sample.__defaults__ = (3, 0.0)
        self.assertEqual(cz.do_zero(reads, rows, "test"), [])
        cz.save(rows, path)
        self.assertEqual(len(cz.missing(cz.load(path, d2))), 12)       # signs still missing
        # sign: every "move" step adds +60 counts on odd IDs, -60 on even IDs

        def ask(prompt):
            if "움직여" in prompt:
                for i in ALL:
                    pos[i] += 60 if i % 2 else -60
            return ""
        rows = cz.load(path, d2)
        cz.do_sign(reads, rows, ask=ask)
        cz.save(rows, path)
        self.assertEqual(cz.missing(cz.load(path, d2)), [])
        from servo_map import ServoMap, load_calibration
        cal = load_calibration(path)
        self.assertEqual(cal[("lf", "shoulder")].n_ref, 1537)
        self.assertEqual(cal[("lf", "shoulder")].sign, 1)       # ID 1
        self.assertEqual(cal[("lf", "thigh")].sign, -1)         # ID 2
        ServoMap(path)                                           # loads with the D2 table

    def test_unsteady_joint_reported_not_written(self):
        k = {"n": 0}

        def wobble(i):
            if i != 5:
                return 2000
            k["n"] += 1
            return 2000 + (k["n"] % 2) * 10
        reads = {n: wobble for n in BUSES}
        rows = cz.load(os.path.join(tempfile.mkdtemp(), "c.csv"))
        cz.sample.__defaults__ = (3, 0.0)
        errs = cz.do_zero(reads, rows, "t")
        self.assertEqual(len(errs), 1)
        self.assertIn("ID 5", errs[0])
        self.assertEqual(rows[("rf", "thigh")]["reference_encoder_count"], "")


if __name__ == "__main__":
    unittest.main(verbosity=1)
