#!/usr/bin/env python3
"""Offline tests of the MuJoCo model, the servo model for system identification and the policy runner. No policy needed."""
import sys
import unittest

import numpy as np

try:
    import mujoco  # noqa: F401
except ImportError:
    print("SKIPPED: pip install mujoco")
    sys.exit(0)

import policy_walk as pw  # noqa: E402
import sysid_servo as sid  # noqa: E402


class Model(unittest.TestCase):
    def test_stands_on_four_feet_and_is_level(self):
        m = mujoco.MjModel.from_xml_path(str(pw.HERE / "baekgu/scene.xml"))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        for _ in range(2000):
            mujoco.mj_step(m, d)
        on_floor = {m.geom(int(g)).name for pair in d.contact.geom for g in pair} - {"floor"}
        self.assertEqual(on_floor, {"lf_foot", "rf_foot", "lb_foot", "rb_foot"})
        self.assertAlmostEqual(m.body_mass.sum(), 2.3, places=3)
        self.assertAlmostEqual(d.qpos[2], 0.255, delta=0.005)
        self.assertGreater(d.xmat[1].reshape(3, 3)[2, 2], 0.999)


class Servo(unittest.TestCase):
    goal = np.radians(10) * np.sign(np.sin(np.arange(2000) * 0.001 * 2 * np.pi))

    def test_step_is_followed_late_and_no_faster_than_the_limit(self):
        p = dict(accel=40, delay=0.04, kp=350, kv=0.4, friction=0.0)
        (q,) = sid.predict(p, [("", self.goal, None)])
        self.assertLess(abs(q[:39]).max(), 1e-6)
        self.assertAlmostEqual(np.degrees(q[450]), 10, delta=0.5)
        t = np.arange(40, 90) * 0.001 - 0.04
        self.assertTrue((q[40:90] <= 0.5 * 40 * t ** 2 + 0.002).all())

    def test_logs_without_load_only_show_the_ratio_to_the_inertia(self):
        a, b = (sid.predict(dict(accel=40, delay=0.04, kp=350 * s, kv=0.4 * s, friction=0.01 * s), [("", self.goal, None)],
                            inertia=0.018 * s)[0] for s in (1, 0.5))
        self.assertLess(np.degrees(abs(a - b)).max(), 0.02)


class Runner(unittest.TestCase):
    def test_stand_command_keeps_the_robot_up_in_both_servo_models(self):
        for servo in ("isaac", "servo"):
            r = pw.Robot("reference", servo, seed=1)
            for _ in range(100):
                r.step((0, 0, 0))
            self.assertEqual(r.falls, 0, servo)
            self.assertAlmostEqual(r.pose()[3], 0.255, delta=0.01)


if __name__ == "__main__":
    unittest.main()
