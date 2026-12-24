"""Run: python3 test_safety.py   (no hardware, no SDK needed)"""
import unittest
from safety import SafetyMonitor, Limits
from joints import ALL, FRONT


def ok(temp=35, volt=12.0, load=10.0):
    return dict(temp=temp, volt=volt, load_pct=load)


class T(unittest.TestCase):
    def setUp(self):
        self.m = SafetyMonitor(list(ALL), Limits(max_missed=3))

    def test_all_ok(self):
        for _ in range(10):
            self.assertIsNone(self.m.update({i: ok() for i in ALL}))

    def test_one_bus_lost_trips(self):
        r = {i: ok() for i in ALL}
        for i in FRONT:
            r[i] = None
        self.assertIsNone(self.m.update(r))
        self.assertIsNone(self.m.update(r))
        self.assertIn("통신 끊김", self.m.update(r))

    def test_single_miss_recovers(self):
        r = {i: ok() for i in ALL}
        for k in range(10):
            r[5] = None if k % 2 else ok()
            self.assertIsNone(self.m.update(r))

    def test_temp_and_voltage(self):
        hot = {**{i: ok() for i in ALL}, 3: ok(temp=60)}
        self.assertIsNone(self.m.update(hot, now=0.0))           # one hot reading: timer starts
        self.assertIsNone(self.m.update(hot, now=0.4))
        self.assertIn("온도", self.m.update(hot, now=0.5))       # held 0.5 s -> stop
        m = SafetyMonitor(list(ALL))
        self.assertIn("전압", m.update({**{i: ok() for i in ALL}, 8: ok(volt=10.0)}))

    def test_single_temp_spike_does_not_stop(self):
        good = {i: ok() for i in ALL}
        for k, temp in enumerate([35, 150, 35, 80, 80, 35, 42, 35]):   # spikes seen 2026-12-22
            self.assertIsNone(self.m.update({**good, 2: ok(temp=temp)}, now=k * 0.1))
        self.assertEqual(self.m.temp_spikes, 2)

    def test_reading_below_limit_restarts_timer(self):
        good = {i: ok() for i in ALL}
        for k in range(20):
            temp = 35 if k % 4 == 3 else 70
            self.assertIsNone(self.m.update({**good, 2: ok(temp=temp)}, now=k * 0.1))

    def test_two_far_apart_hot_readings_do_not_stop(self):
        hot = {**{i: ok() for i in ALL}, 4: ok(temp=150)}
        self.assertIsNone(self.m.update(hot, now=0.0))
        self.assertIsNone(self.m.update(hot, now=5.0))    # stalled loop: 2 readings only
        self.assertIn("온도", self.m.update(hot, now=5.1))   # third hot reading in a row

    def test_invalid_telemetry_trips(self):
        nan = float("nan")
        for bad in (ok(temp=nan), ok(volt=nan), ok(load=nan), ok(temp=None), {"temp": 35, "volt": 12.0}):
            m = SafetyMonitor(list(ALL))
            self.assertIn("잘못됨", m.update({**{i: ok() for i in ALL}, 4: bad}), bad)

    def test_sustained_load_is_seconds_at_any_rate(self):
        for hz in (10, 50):                                       # bus tool and walking loop
            m = SafetyMonitor(list(ALL))
            r = {**{i: ok() for i in ALL}, 9: ok(load=-90)}
            trip = next(k for k in range(5 * hz) if m.update(r, now=k / hz))
            self.assertAlmostEqual(trip / hz, 1.5, delta=1 / hz)
            self.assertEqual(m.kind, "load")

    def test_load_spike_restarts_timer(self):
        for k in range(100):
            r = {**{i: ok() for i in ALL}, 9: ok(load=10 if k % 50 == 49 else 95)}   # 1 s bursts
            self.assertIsNone(self.m.update(r, now=k * 0.02))

    def test_voltage_hold_and_hard_limits(self):
        good = {i: ok() for i in ALL}
        for v in (13.0, 10.4):                                    # regeneration bump, sag seen 2026-12-22
            self.assertIn("전압", SafetyMonitor(list(ALL)).update({**good, 2: ok(volt=v)}, now=0.0))   # bench rule
            m = SafetyMonitor(list(ALL), Limits(volt_hold_s=0.5, volt_hold_n=3))
            self.assertIsNone(m.update({**good, 2: ok(volt=v)}, now=0.0))
            self.assertIsNone(m.update(good, now=0.02))
            seen = [m.update({**good, 2: ok(volt=v)}, now=1 + k * 0.02) for k in range(26)]
            self.assertTrue(all(x is None for x in seen[:25]))
            self.assertIn("전압", seen[25])                        # 0.5 s without a good reading
        for v in (8.9, 13.6):
            m = SafetyMonitor(list(ALL), Limits(volt_hold_s=0.5, volt_hold_n=3))
            self.assertIn("즉시", m.update({**good, 2: ok(volt=v)}, now=0.0))
            self.assertEqual(m.kind, "volt_hard")

    def test_worst_rule_wins(self):
        r = {**{i: ok() for i in ALL}, 1: ok(temp=70), 12: None}
        for k in range(4):
            self.m.update(r, now=k * 0.3)
        self.assertEqual(self.m.kind, "comm")                     # hot ID 1 does not hide lost ID 12


if __name__ == "__main__":
    unittest.main()
