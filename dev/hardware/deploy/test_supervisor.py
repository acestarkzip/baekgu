"""Offline tests for supervisor.py: python3 test_supervisor.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from supervisor import RUN, STAND, STOP, Supervisor  # noqa: E402

NAN, INF = float("nan"), float("inf")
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
        args = dict(now=self.t, sensor_time=self.t, roll=0.0, pitch=0.0, telemetry=tel(), q=Q, target=Q,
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
        self.assertNotEqual(self.go(telemetry=tel(temp=61))[0], STOP)   # one hot reading is not enough
        states = [self.go(telemetry=tel(temp=61))[0] for _ in range(30)]  # 20 ms steps
        self.assertEqual(states[-1], STOP)                                # held >= temp_hold_s
        self.assertEqual(states.index(STOP), 24)                          # 0.5 s after the first
        s = Supervisor(IDS)
        bad = tel()
        bad[7] = None
        for k in range(3):
            st, _, why = s.step(now=k, sensor_time=k, roll=0, pitch=0, telemetry=bad, q=Q, target=Q,
                                phone_cmd=(0, 0, 0), phone_time=k)
        self.assertEqual(st, STOP)
        self.assertIn("통신", why)

    def test_voltage_dip_stands_then_runs_again(self):
        for _ in range(100):
            self.go()
        for _ in range(5):                                                # 0.1 s at 10.4 V
            st, c, why = self.go(telemetry=tel(volt=10.4))
            self.assertEqual(st, STAND)
            self.assertIn("전압", why)
        self.assertTrue(0.2 < c[0] < 0.3)                                 # easing off, not a jump to zero
        self.assertEqual(self.go()[0], RUN)

    def test_low_voltage_that_lasts_latches_stop(self):
        states = [self.go(telemetry=tel(volt=10.4))[0] for _ in range(30)]
        self.assertTrue(14 <= states.index(STOP) <= 16, states.index(STOP))   # 0.3 s
        self.assertEqual(self.go()[0], STOP)
        self.s.reset()
        self.assertEqual(self.go()[0], RUN)

    def test_tracking_error_needs_time(self):
        far = list(Q)
        far[2] += 0.6
        for _ in range(14):
            self.assertEqual(self.go(q=far)[0], RUN)
        self.assertEqual(self.go(q=far)[0], STOP)

    def test_phone_stop_and_overruns(self):
        self.assertEqual(self.go(phone_stop=True)[0], STOP)
        s = Supervisor(IDS)
        states = [s.step(now=k, sensor_time=k, roll=0, pitch=0, telemetry=tel(), q=Q, target=Q,
                         phone_cmd=(0, 0, 0), phone_time=k, loop_dt=0.05)[0] for k in range(5)]
        self.assertEqual(states, [RUN] * 4 + [STOP])


    def assert_latched_stop(self, **kw):
        self.s.reset()
        self.assertEqual(self.go()[0], RUN)
        st, c, why = self.go(**kw)
        self.assertEqual((st, c), (STOP, [0.0, 0.0, 0.0]), kw)
        self.assertTrue(why)
        self.assertEqual(self.go()[0], STOP)      # good input again: still stopped

    def test_bad_joint_arrays_stop(self):
        for bad in (Q[:3], Q + [0.0], [], None, Q[:5] + [NAN] + Q[6:], Q[:11] + [INF], Q[:11] + [None]):
            self.assert_latched_stop(q=bad)
            self.assert_latched_stop(target=bad)

    def test_bad_imu_time_and_telemetry_stop(self):
        for kw in (dict(roll=NAN), dict(pitch=INF), dict(roll=None), dict(now=NAN), dict(loop_dt=NAN),
                   dict(telemetry=None), dict(telemetry=tel(temp=NAN)), dict(telemetry=tel(load_pct=NAN))):
            self.assert_latched_stop(**kw)

    def test_stale_sensors_stop(self):
        self.assertEqual(self.go(sensor_time=self.t - 0.05)[0], RUN)     # 0.07 s old
        for bad in (self.t - 0.2, self.t + 10.0, NAN, None):
            self.assert_latched_stop(sensor_time=bad)
        with self.assertRaises(TypeError):        # the caller cannot forget it
            self.s.step(now=0, roll=0, pitch=0, telemetry=tel(), q=Q, target=Q, phone_cmd=(0, 0, 0), phone_time=0)

    def test_bad_phone_input_stands(self):
        for kw in (dict(cmd=(NAN, NAN, NAN)), dict(cmd=(0.3, 0)), dict(cmd=None),
                   dict(phone_time=NAN), dict(phone_time=1e9)):
            self.s.reset()
            for _ in range(100):
                st, c, _ = self.go(**kw)
            self.assertEqual((st, c), (STAND, [0.0, 0.0, 0.0]), kw)
            self.assertEqual(self.go()[0], RUN)   # good command again -> runs

    def test_phone_stop_wins_over_bad_input(self):
        self.assertEqual(self.go(phone_stop=True, q=None)[2], "휴대폰 정지 버튼")


if __name__ == "__main__":
    unittest.main(verbosity=1)
