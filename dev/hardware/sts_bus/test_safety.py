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
        hot = {**{i: ok() for i in ALL}, 3: ok(temp=60)}
        self.assertIsNone(self.m.update(hot, now=0.0))           # one hot reading: timer starts
        self.assertIsNone(self.m.update(hot, now=0.4))
        self.assertIn("온도", self.m.update(hot, now=0.5))       # held 0.5 s -> stop

    def volts(self, volts, dt, m=None):
        """Feed one voltage sequence to ID 8; returns (monitor, index of the first stop or None, reason)."""
        m = m or SafetyMonitor(list(ALL))
        for k, v in enumerate(volts):
            why = m.update({**{i: ok() for i in ALL}, 8: ok(volt=v)}, now=k * dt)
            if why:
                return m, k, why
        return m, None, None

    def test_short_voltage_dip_does_not_stop(self):
        # the 2026-12-22 sag: 12.2 V, up to 12.6 V, down to 10.4 V within ~0.1 s, here back up again
        m, k, _ = self.volts([12.2, 12.6, 11.8, 11.0, 10.4, 10.4, 11.5, 12.2] * 5, 0.02)
        self.assertIsNone(k)
        self.assertEqual(m.volt_dips, 5)
        self.assertFalse(m.volt_low)

    def test_low_voltage_that_lasts_stops(self):
        m, k, why = self.volts([12.0] + [10.4] * 50, 0.02)          # 50 Hz walking loop
        self.assertIn("전압", why)
        self.assertTrue(0.28 <= (k - 1) * 0.02 <= 0.33, k)
        self.assertTrue(m.volt_low)
        self.assertEqual(self.volts([12.0] + [10.4] * 50, 0.1)[1], 4)   # 10 Hz monitor: 0.3 s
        self.assertEqual(self.volts([10.4] * 9, 5.0)[1], 2)             # stalled loop: 3 readings needed

    def test_severe_voltage_stops_without_the_wait(self):
        for v in (13.0, 8.5):
            self.assertEqual(self.volts([12.0] + [v] * 9, 0.02)[1], 3, v)    # third reading in a row
            self.assertIsNone(self.volts([12.0, v, v, 12.0] * 5, 0.02)[1], v)

    def test_lower_min_volt_is_respected(self):
        m = SafetyMonitor(list(ALL), Limits(min_volt=8.0))                    # monitor --min-volt 8
        self.assertIsNone(self.volts([8.5] * 50, 0.02, m)[1])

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
