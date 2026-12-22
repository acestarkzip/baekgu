"""Offline tests for supervisor.py: python3 test_supervisor.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from supervisor import RUN, STAND, STOP, Supervisor  # noqa: E402

IDS = list(range(1, 13))
Q = [0.0, 0.35, -0.52] * 4


def tel(**kw):
    t = dict(temp=35, volt=12.0, load_pct=10.0)
    t.update(kw)
    return {i: dict(t) for i in IDS}


class T(unittest.TestCase):
    def setUp(self):
        self.s = Supervisor(IDS)
        self.t = 0.0

    def go(self, cmd=(0.3, 0, 0), phone_dt=0.0, **kw):
        self.t += 0.02
        args = dict(now=self.t, roll=0.0, pitch=0.0, telemetry=tel(), q=Q, target=Q,
                    phone_cmd=cmd, phone_time=self.t - phone_dt)
        args.update(kw)
        return self.s.step(**args)

    def test_ramp_and_clamp(self):
        st, c, _ = self.go(cmd=(2.0, 0, 5.0))
        self.assertEqual(st, RUN)
        self.assertAlmostEqual(c[0], 0.01)       # 0.5 m/s^2 * 20 ms
        for _ in range(200):
            st, c, _ = self.go(cmd=(2.0, 0, 5.0))
        self.assertAlmostEqual(c[0], 0.3)
        self.assertAlmostEqual(c[2], 0.8)

    def test_phone_lost_stands_not_stops(self):
        for _ in range(100):
            self.go()
        st, c, why = self.go(phone_dt=0.5)
        self.assertEqual(st, STAND)
        self.assertLess(c[0], 0.3)                # ramping down, not a jump
        for _ in range(100):
            st, c, _ = self.go(phone_dt=0.5)
        self.assertEqual(c, [0.0, 0.0, 0.0])
        self.assertEqual(self.go()[0], RUN)       # link back -> runs again

    def test_tilt_latches_stop(self):
        st, c, why = self.go(pitch=0.7)
        self.assertEqual(st, STOP)
        self.assertIn("기울기", why)
        self.assertEqual(self.go()[0], STOP)      # stays stopped
        self.s.reset()
        self.assertEqual(self.go()[0], RUN)

    def test_servo_rules(self):
        self.assertEqual(self.go(telemetry=tel(temp=61))[0], STOP)
        s = Supervisor(IDS)
        bad = tel()
        bad[7] = None
        for k in range(3):
            st, _, why = s.step(now=k, roll=0, pitch=0, telemetry=bad, q=Q, target=Q,
                                phone_cmd=(0, 0, 0), phone_time=k)
        self.assertEqual(st, STOP)
        self.assertIn("통신", why)

    def test_tracking_error_needs_time(self):
        far = list(Q)
        far[2] += 0.6
        for _ in range(14):
            self.assertEqual(self.go(q=far)[0], RUN)
        self.assertEqual(self.go(q=far)[0], STOP)

    def test_phone_stop_and_overruns(self):
        self.assertEqual(self.go(phone_stop=True)[0], STOP)
        s = Supervisor(IDS)
        states = [s.step(now=k, roll=0, pitch=0, telemetry=tel(), q=Q, target=Q, phone_cmd=(0, 0, 0),
                         phone_time=k, loop_dt=0.05)[0] for k in range(5)]
        self.assertEqual(states, [RUN] * 4 + [STOP])


if __name__ == "__main__":
    unittest.main(verbosity=1)
