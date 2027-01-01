"""Run from this directory with Python 3, without Isaac Lab or a GPU."""
import csv
import unittest
from collections import Counter
from pathlib import Path

from checks import classify, inventory
from export import CASES, SERIES, extract

HERE = Path(__file__).resolve().parent


def read(name):
    with (HERE / name).open(newline="") as f:
        return list(csv.DictReader(f))


class Evidence(unittest.TestCase):
    def test_limits(self):
        self.assertEqual(classify(.35, .70, -.30), (False, False, False))
        self.assertEqual(classify(.26, .35, -.52, right=True), (True, False, False))
        self.assertEqual(classify(-.37, .75, -1.23, right=True), (True, True, True))
        with self.assertRaises(ValueError):
            classify(0, float("nan"), -.52)

    def test_parts(self):
        rows = list(inventory())
        self.assertEqual(len(rows), 22)
        self.assertEqual([list(map(str, r)) for r in rows], [list(r.values()) for r in read("mesh.csv")])
        self.assertTrue(all(r[5] == r[7] == 0 for r in rows))

    def test_plan_and_evidence(self):
        plan = read("plan.csv")
        cells = {tuple(r.values()) for r in plan}
        self.assertEqual(len(plan), 36)
        self.assertEqual(len(cells), 36)
        self.assertEqual(Counter(x[:-1] for x in cells), Counter({x[:-1]: 2 for x in cells}))
        self.assertEqual({x[-1] for x in cells}, {"17", "19"})
        runs = read("runs.csv")
        saved = {(r["series"], r["id"]): r for r in runs}
        self.assertEqual(len(runs), len(saved))
        seen = Counter()
        for row in read("motions.csv"):
            key = row["series"], row["id"]
            n = int(saved[key]["n"])
            seen[key, row["motion"]] += 1
            for k, value in row.items():
                if k.endswith("_count"):
                    if value == "":
                        self.assertNotIn(k, ("fell_count", "leg_out_count", "overload_count"))
                        self.assertNotEqual(key[0], "design")
                    else:
                        self.assertTrue(0 <= int(value) <= n)
        expected = Counter()
        for key, run in saved.items():
            _, n, guard = SERIES[key[0]]
            self.assertEqual((int(run["n"]), int(run["guard_mib"])), (n, guard))
            if key[0] == "design":
                self.assertIn(tuple(run[k] for k in plan[0]), cells)
            if run["outcome"] == "done":
                self.assertGreaterEqual(int(run["min_free_mib"]), guard)
                expected.update((key, k) for k in CASES)
            else:
                self.assertEqual(run["outcome"], "low_vram")
                self.assertLess(int(run["min_free_mib"]), guard)
        self.assertEqual(seen, expected)

    def test_incomplete(self):
        sample = dict(mode="lean50p8", n=50000, t=10, ok=False, reason="low_vram",
                      elapsed=2, id="fixture", total_g=3000, accel=18, seed=17, min_free=990)
        self.assertEqual(extract("guard", sample)[1], [])
        sample.update(ok=True, reason="done", min_free=1200, cases={})
        with self.assertRaises(ValueError):
            extract("guard", sample)


if __name__ == "__main__":
    unittest.main()
