"""Run: python3 test_safety.py   (no hardware, no SDK needed)"""
import unittest
from safety import SafetyMonitor, Limits
from joints import ALL, FRONT


def ok(temp=35, volt=12.0, load=10.0):
    return dict(temp=temp, volt=volt, load_pct=load)


class T(unittest.TestCase):
    def setUp(self):
        self.m = SafetyMonitor(list(ALL), Limits(max_missed=3, load_cycles=3))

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
        self.assertIn("온도", self.m.update({**{i: ok() for i in ALL}, 3: ok(temp=60)}))
        m = SafetyMonitor(list(ALL))
        self.assertIn("전압", m.update({**{i: ok() for i in ALL}, 8: ok(volt=10.0)}))

    def test_invalid_telemetry_trips(self):
        nan = float("nan")
        for bad in (ok(temp=nan), ok(volt=nan), ok(load=nan), ok(temp=None), {"temp": 35, "volt": 12.0}):
            m = SafetyMonitor(list(ALL))
            self.assertIn("잘못됨", m.update({**{i: ok() for i in ALL}, 4: bad}), bad)

    def test_sustained_load_only(self):
        r = {i: ok() for i in ALL}
        r[9] = ok(load=-90)
        self.assertIsNone(self.m.update(r))
        r[9] = ok()
        self.assertIsNone(self.m.update(r))  # spike then recovery resets the count
        r[9] = ok(load=95)
        self.assertIsNone(self.m.update(r))
        self.assertIsNone(self.m.update(r))
        self.assertIn("부하", self.m.update(r))


if __name__ == "__main__":
    unittest.main()
