"""Offline tests for unit1.py (no hardware, no simulator): python3 test_unit1_config.py"""
import csv
import math
import random
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "robot/deploy"), str(ROOT / "robot/sts_bus")]
import capture_zero  # noqa: E402
import unit1  # noqa: E402
from crawl_gait import JOINTS, LEGS, ik  # noqa: E402
from servo_map import AXES, STANCE, Cal, joint_axis  # noqa: E402
from supervisor import SIT, STOP  # noqa: E402

CAL = {(leg, a): Cal(2048, 1 if leg[0] == "l" else -1, unit1.STANCE[a]) for leg in LEGS for a in AXES}


def full(pose):
    return {j: pose[joint_axis(j)] for j in JOINTS}


def reachable(rng):
    """Random pose inside the unit 1 range."""
    q = {}
    for j in JOINTS:
        if not j.endswith("shin"):
            q[j] = rng.uniform(*unit1.joint_range(j))
    for leg in LEGS:
        th = q[f"{leg}_thigh"]
        q[f"{leg}_shin"] = unit1.knee_angle(th, rng.uniform(*unit1.crank_range(th)))
    return {j: q[j] for j in JOINTS}


class T(unittest.TestCase):
    def test_numbers_equal_the_urdf(self):
        joints = {j.get("name"): j for j in ET.parse(ROOT / "simulation/yertle_c018/baekgu_yertle_c018.urdf").getroot().iter("joint")}
        for name in JOINTS:
            lim, xyz = joints[name].find("limit"), [float(x) for x in joints[name].find("origin").get("xyz").split()]
            for a, b in zip(unit1.joint_range(name), (lim.get("lower"), lim.get("upper"))):
                self.assertAlmostEqual(a, float(b), places=4, msg=name)
            leg, axis = name[:2], joint_axis(name)
            want = {"shoulder": [*unit1.Leg.HIP[leg], 0.0], "knee": [0.0, 0.0, -unit1.Leg.L1],
                    "thigh": [0.0, unit1.Leg.YO if leg[0] == "l" else -unit1.Leg.YO, 0.0]}[axis]
            for a, b in zip(xyz, want):
                self.assertAlmostEqual(a, b, places=6, msg=name)

    def test_linkage(self):
        self.assertAlmostEqual(math.degrees(unit1.knee_servo(math.radians(29.674), math.radians(-60.927))), 20.19, delta=0.05)   # CAD
        for th in (0.25, 0.6, 1.09):
            lo, hi = unit1.crank_range(th)
            for k in range(11):
                c = lo + (hi - lo) * k / 10
                self.assertAlmostEqual(unit1.knee_servo(th, unit1.knee_angle(th, c)), c, places=9)

    def test_old_zero_jig_is_refused(self):
        """The D2 jig pose lies beyond the printed stop (crank 35 deg, stop about 24 deg)."""
        with self.assertRaisesRegex(ValueError, "outside the unit 1 range"):
            unit1.Linkage().motor(STANCE["thigh"], STANCE["knee"])
        with tempfile.TemporaryDirectory() as d:
            for robot in ("d2", "unit1"):
                path, rows = f"{d}/{robot}.csv", capture_zero.load(f"{d}/none", capture_zero.STANCES[robot])
                for r in rows.values():
                    r.update(reference_encoder_count=2048, physical_sign=1)
                capture_zero.save(rows, path)
            with self.assertRaisesRegex(ValueError, "jig stance"):
                unit1.servo_map(f"{d}/d2.csv")
            unit1.servo_map(f"{d}/unit1.csv")
            with self.assertRaisesRegex(ValueError, "다른 로봇"):
                capture_zero.load(f"{d}/d2.csv", capture_zero.STANCES["unit1"])

    def test_jig_poses_have_one_meaning(self):
        self.assertEqual(capture_zero.STANCES, {"unit1": unit1.STANCE, "d2": STANCE})

    def test_counts_round_trip(self):
        rng, sm = random.Random(1), unit1.servo_map(CAL)
        self.assertEqual(set(sm.to_counts(full(unit1.STANCE)).values()), {2048})
        for _ in range(300):
            q = reachable(rng)
            back = sm.to_joints(sm.to_counts(q))
            for j in JOINTS:
                self.assertLess(abs(back[j] - q[j]), 0.006, j)

    def test_out_of_range_targets(self):
        rng, sm, base = random.Random(2), unit1.servo_map(CAL), full(unit1.STANCE)
        for bad in ({"lf_shoulder": -0.12}, {"rf_shoulder": 0.12}, {"lb_shoulder": 0.40}, {"lf_thigh": 0.1}, {"rb_shin": -0.52}):
            with self.assertRaises(ValueError):
                sm.to_counts({**base, **bad})
        self.assertEqual(unit1.clamp_targets(base), (base, {}))
        for _ in range(500):                                                    # anything becomes something the leg can do
            q = {j: rng.uniform(-3, 3) for j in JOINTS}
            out, cut = unit1.clamp_targets(q)
            sm.to_counts(out)
            self.assertEqual(set(cut), {j for j in JOINTS if out[j] != q[j]})
        with self.assertRaises(ValueError):
            unit1.clamp_targets({**base, "lf_shin": math.nan})

    def test_readings_never_raise(self):
        sm = unit1.servo_map(CAL)
        n = sm.to_counts(full(unit1.STANCE))
        self.assertTrue(math.isnan(sm.to_joints({**n, "lf_shin": n["lf_shin"] + 600})["lf_shin"]))
        self.assertTrue(math.isnan(sm.to_joints({**n, "lf_thigh": 0})["lf_shin"]))
        for c in range(0, 4096, 7):
            sm.to_joints({**n, "lf_shin": c, "rb_thigh": c})

    def test_crawl_stays_inside_the_leg_range(self):
        rng, gait, sm = random.Random(3), unit1.Crawl(), unit1.servo_map(CAL)
        gait.start_from(list(full(unit1.STANCE).values()))
        last = list(full(unit1.STANCE).values())
        for _ in range(200):
            cmd = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1, 1))
            for _ in range(rng.randrange(1, 120)):
                q = gait.step(cmd)
                out, cut = unit1.clamp_targets(dict(zip(JOINTS, q)))
                self.assertFalse(cut)
                sm.to_counts(out)
                self.assertLess(max(abs(a - b) for a, b in zip(q, last)), 0.12)          # rad per 20 ms step
                last = q

    def test_poses(self):
        for pose, height in ((unit1.STANCE, 0.230), (unit1.CROUCH, 0.220)):
            want = ik("lf", 0.0, unit1.Leg.YO, -(height - unit1.FOOT), unit1.Leg)
            for a, b in zip((pose["shoulder"], pose["thigh"], pose["knee"]), want):
                self.assertAlmostEqual(a, b, places=3)
            unit1.servo_map(CAL).to_counts(full(pose))

    def run_supervisor(self, temp, seconds=4.0):
        sup, q, seen = unit1.supervisor(), list(full(unit1.STANCE).values()), []
        for k in range(int(seconds / 0.02)):
            t = k * 0.02
            tele = {i: dict(temp=temp if i == 3 else 30, volt=12.0, load_pct=20.0) for i in range(1, 13)}
            state, cmd, _ = sup.step(now=t, sensor_time=t, roll=0.0, pitch=0.0, telemetry=tele, q=q, target=q,
                                     phone_cmd=(1.0, 1.0, 1.0), phone_time=t)
            seen.append((state, cmd))
            q = sup.sit_target or q
        return seen, q

    def test_heat_and_speed_limits(self):
        seen, _ = self.run_supervisor(49)
        self.assertEqual(seen[-1][0], "RUN")
        for a, b in zip(seen[-1][1], (0.05, 0.0, 0.095)):
            self.assertAlmostEqual(a, b)
        seen, q = self.run_supervisor(50)                                       # 50 C: sits, then torque off
        self.assertEqual([s for s, _ in seen if s in (SIT, STOP)][0], SIT)
        self.assertEqual(seen[-1][0], STOP)
        for a, b in zip(q, full(unit1.CROUCH).values()):
            self.assertAlmostEqual(a, b, places=6)
        body = unit1.body()
        for temp, level in ((41, "GOOD"), (45, "SLOW"), (48, "REST")):
            for k in range(200):
                care = body.update({i: dict(temp=temp, volt=12.0, load_pct=10.0) for i in range(1, 13)}, now=temp * 10 + k * 0.02)
            self.assertEqual(care.level, level, temp)
        self.assertEqual(body.jam.cap_pct, 40.0)

    def test_torque_limit_default_of_prepare(self):
        text = (ROOT / "robot/sts_bus/baekgu_bus.py").read_text(encoding="utf-8")
        self.assertIn(f'"--torque-limit", type=int, default={unit1.TORQUE_LIMIT}', text)

    def test_jig_csv_columns(self):
        rows = capture_zero.load("/nonexistent", capture_zero.STANCES["unit1"])
        self.assertEqual({(r["axis"], r["reference_q_rad"]) for r in rows.values()}, set(unit1.STANCE.items()))
        self.assertEqual(csv.DictReader([",".join(capture_zero.COLS)]).fieldnames, capture_zero.COLS)


if __name__ == "__main__":
    unittest.main(verbosity=1)
