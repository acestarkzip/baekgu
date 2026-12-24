"""Offline tests for supervisor.py: python3 test_supervisor.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from servo_map import WORK_RANGE, joint_axis  # noqa: E402
from supervisor import CROUCH, RUN, SIT, STAND, STOP, Supervisor  # noqa: E402

NAN, INF = float("nan"), float("inf")
IDS = list(range(1, 13))
Q = [0.0, 0.35, -0.52] * 4
NAMES = [f"{leg}_{j}" for leg in ("lf", "rf", "lb", "rb") for j in ("shoulder", "thigh", "shin")]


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

    # --- controlled stop (SIT), 2026-12-23 ---
    def sit_run(self, seconds=4.0, **kw):
        """Walk, then keep passing kw; the fake servos follow the written target exactly."""
        self.s = Supervisor(IDS, joint_names=NAMES)
        for _ in range(100):
            self.go()
        out, tgt = [], list(Q)
        for _ in range(int(seconds / 0.02)):
            st, c, why = self.go(q=tgt, target=tgt, **kw)
            out.append((st, c, why, self.s.sit_target))
            tgt = self.s.sit_target or tgt
        return out

    def test_phone_stop_sits_then_stops(self):
        out = self.sit_run(phone_stop=True)
        states = [o[0] for o in out]
        n = states.index(STOP)
        self.assertEqual(set(states[:n]), {SIT})
        self.assertEqual(set(states[n:]), {STOP})
        self.assertAlmostEqual(n * 0.02, 0.6 + 0.3 + 1.4, delta=0.06)     # slow down, stand, lower + hold
        self.assertEqual({o[2] for o in out}, {"휴대폰 정지 버튼"})
        down = [o[3] for o in out[:n] if o[3]]
        self.assertTrue(all(o[1] == [0.0, 0.0, 0.0] for o in out[:n] if o[3]))   # walks no more while lowering
        want = [CROUCH[joint_axis(j)] for j in NAMES]
        for a, b in zip(down[-1], want):
            self.assertAlmostEqual(a, b, places=6)
        path = [list(Q)] + down
        v = [[(b - a) / 0.02 for a, b in zip(p, r)] for p, r in zip(path, path[1:])]
        acc = max(abs(b - a) / 0.02 for p, r in zip(v, v[1:]) for a, b in zip(p, r))
        self.assertLess(acc, 8.7)                 # slowest servo setting (register 85 = 50)

    def test_crouch_inside_working_range(self):
        for axis, x in CROUCH.items():
            self.assertTrue(WORK_RANGE[axis][0] <= x <= WORK_RANGE[axis][1], axis)

    def test_soft_servo_faults_sit(self):
        for kw, delay in ((dict(temp=61), 0.5), (dict(volt=10.3), 0.5), (dict(volt=13.0), 0.5), (dict(load_pct=85), 1.5)):
            states = [o[0] for o in self.sit_run(seconds=6.0, telemetry=tel(**kw))]
            self.assertAlmostEqual(states.index(SIT) * 0.02, delay, delta=0.021, msg=kw)
            self.assertNotIn(STOP, states[:states.index(SIT)])
            self.assertEqual(states[-1], STOP)

    def test_voltage_blip_keeps_walking(self):
        for v in (13.0, 10.4):                    # one reading; both were a latched torque-off before
            self.s = Supervisor(IDS, joint_names=NAMES)
            self.assertEqual(self.go(telemetry=tel(volt=v))[0], RUN)
            self.assertEqual(self.go()[0], RUN)

    def test_hard_faults_cut_during_sit(self):
        lost = tel()
        lost[12] = None
        for kw, steps in ((dict(phone_cut=True), 1), (dict(pitch=0.7), 1), (dict(q=None), 1), (dict(telemetry=lost), 3),
                          (dict(telemetry=tel(volt=8.5)), 1), (dict(telemetry={**tel(temp=70), 12: None}), 3)):
            self.s = Supervisor(IDS, joint_names=NAMES)
            self.assertEqual(self.go(phone_stop=True)[0], SIT)
            for _ in range(steps):
                st, _, why = self.go(phone_stop=True, **kw)
            self.assertEqual(st, STOP, kw)
            self.assertIsNone(self.s.sit_target)

    def test_sit_is_latched_and_reset(self):
        self.s = Supervisor(IDS, joint_names=NAMES)
        self.go(phone_stop=True)
        self.assertEqual(self.go()[0], SIT)       # button released: still going down
        self.s.reset()
        self.assertEqual(self.go()[0], RUN)

    def test_phone_gone_for_long_sits(self):
        self.s = Supervisor(IDS, joint_names=NAMES)
        for _ in range(1000):                     # 20 s before the phone ever connects: keeps standing
            st = self.go(phone_time=None)[0]
        self.assertEqual(st, STAND)
        for _ in range(50):
            self.go()
        t0, seen = self.t, []
        for _ in range(int(14 / 0.02)):
            st, _, why = self.go(phone_time=t0)
            if not seen or seen[-1][1] != st:
                seen.append((self.t - t0, st, why))
        self.assertEqual([x[1] for x in seen], [RUN, STAND, SIT, STOP])
        self.assertAlmostEqual(seen[2][0], 10.0, delta=0.05)
        self.assertIn("휴대폰 신호", seen[2][2])

    def test_phone_back_in_time_walks_again(self):
        self.s = Supervisor(IDS, joint_names=NAMES)
        self.go()
        for _ in range(450):                      # 9 s
            self.assertNotEqual(self.go(phone_dt=5.0)[0], SIT)
        self.assertEqual(self.go()[0], RUN)
        for _ in range(450):                      # the 10 s start again
            self.assertNotEqual(self.go(phone_dt=5.0)[0], SIT)

    def test_phone_gone_without_joint_names_only_stands(self):
        self.go()                                 # no SIT possible: cutting torque would drop a standing robot
        for _ in range(1000):
            st = self.go(phone_dt=5.0)[0]
        self.assertEqual(st, STAND)

    def test_config_fault_sits(self):
        self.s = Supervisor(IDS, joint_names=NAMES)
        self.assertEqual(self.go()[0], RUN)
        st, _, why = self.go(config_fault="ID 8: 41(가속) 읽음 0, 요청 254")
        self.assertEqual(st, SIT)
        self.assertIn("ID 8", why)

    def test_no_joint_names_stops_at_once(self):
        self.assertEqual(self.go(phone_stop=True)[0], STOP)
        for bad in (NAMES[:11], NAMES[:11] + [NAMES[0]], NAMES[:11] + ["rb_knee"]):
            with self.assertRaises(ValueError):
                Supervisor(IDS, joint_names=bad)


if __name__ == "__main__":
    unittest.main(verbosity=1)
