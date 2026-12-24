"""Offline tests for body_state.py, body_screen.py and how they reach the supervisor and the phone: python3 test_body_state.py"""
import csv
import json
import sys
import tempfile
import unittest
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "phone")]
from body_screen import DemoServos, RealServos  # noqa: E402
from body_state import GOOD, ID_OF, REST, SLOW, BodyLog, BodyState  # noqa: E402
from phone_server import CommandSource, serve  # noqa: E402
from supervisor import RUN, SIT, STOP, Supervisor  # noqa: E402

JOINTS = list(ID_OF)
Q = [0.0, 0.35, -0.52] * 4


def tel(one=None, **kw):
    base = dict(temp=35, volt=12.0, load_pct=10.0)
    out = {i: dict(base) for i in range(1, 13)}
    for i in out if one is None else [ID_OF[one]]:
        out[i].update(kw)
    return out


class Body(unittest.TestCase):
    def setUp(self):
        self.b, self.t = BodyState(JOINTS), 0.0

    def go(self, telemetry, seconds=1.5, **kw):
        for _ in range(round(seconds / 0.02)):
            self.t += 0.02
            care = self.b.update(telemetry, self.t, **kw)
        return care

    def test_unknown_until_enough_readings(self):
        self.assertFalse(self.b.ready)
        self.b.update(tel(), 0.02)
        self.assertFalse(self.b.ready)
        self.assertEqual(self.go(tel()).level, GOOD)
        self.assertTrue(self.b.ready)

    def test_false_readings_are_ignored(self):
        self.go(tel())
        for k in range(200):                            # 1 of 5 readings false: worse than ever measured
            bad = tel("lf_shin", temp=150, volt=6.0) if k % 5 == 0 else tel()
            self.assertEqual(self.go(bad, 0.02).level, GOOD)

    def test_warm_walks_slower_then_hot_rests_then_cools(self):
        self.assertEqual(self.go(tel("rb_shin", temp=44)).slow, 1.0)
        c = self.go(tel("rb_shin", temp=50))
        self.assertEqual((c.level, c.rest), (SLOW, None))
        self.assertAlmostEqual(c.slow, 0.75)
        self.assertIn("오른쪽 뒤 무릎", c.note)
        c = self.go(tel("rb_shin", temp=55))
        self.assertEqual(c.level, REST)
        self.assertIn("오른쪽 뒤 무릎", c.rest)
        self.assertEqual(self.go(tel("rb_shin", temp=43)).level, REST)     # not cool enough yet
        self.assertFalse(self.b.ready)
        self.assertEqual(self.go(tel("rb_shin", temp=41)).level, GOOD)
        self.assertTrue(self.b.ready)

    def test_hot_servo_that_goes_silent_has_not_cooled(self):
        self.go(tel("lf_thigh", temp=58))
        gone = tel()
        gone[ID_OF["lf_thigh"]] = None
        self.assertEqual(self.go(gone, 3).level, REST)
        self.assertEqual(self.go(tel(), 3).level, GOOD)

    def test_low_voltage_needs_most_servos(self):
        self.assertEqual(self.go(tel("lf_shin", volt=10.0)).level, GOOD)
        c = self.go(tel(volt=10.7))
        self.assertEqual((c.level, c.slow), (SLOW, 0.5))
        self.assertEqual(self.go(tel(volt=11.0)).level, SLOW)              # no flicker around the limit
        self.assertEqual(self.go(tel(volt=11.2)).level, GOOD)

    def test_bad_telemetry_never_raises_and_is_json(self):
        for bad in ({}, {1: None}, tel(temp=float("nan")), tel(volt=None), tel(load_pct="x"), tel(temp=True)):
            self.go(bad)
            self.assertFalse(self.b.ready)
            json.dumps(self.b.snapshot(), allow_nan=False)

    def test_joint_order_follows_names(self):
        order = JOINTS[::-1]
        b = BodyState(order)
        for k in range(100):
            b.update(tel("rf_shin", load_pct=60, temp=50), k * 0.02, q=[0.0] * 12, target=[0.3 if j == "rf_shin" else 0.0 for j in order])
        self.assertEqual((b.jammed, b.snapshot()["hottest"]), ("rf_shin", "rf_shin"))
        with self.assertRaises(ValueError):
            BodyState(JOINTS[:11])

    def test_jam(self):
        k = JOINTS.index("lb_shin")
        far = list(Q)
        far[k] -= 0.3
        self.assertEqual(self.go(tel("lb_shin", load_pct=-60), 0.36, q=Q, target=far).level, GOOD)
        c = self.go(tel("lb_shin", load_pct=-60), 0.1, q=Q, target=far)
        self.assertEqual(c.level, REST)
        self.assertIn("왼쪽 뒤 무릎", c.rest)
        self.assertEqual(self.go(tel(), q=Q, target=Q).level, REST)        # latched until a person looked
        self.b.clear_jam()
        self.assertEqual(self.go(tel(), q=Q, target=Q).level, GOOD)

    def test_jam_with_soft_legs(self):
        far = list(Q)
        far[JOINTS.index("lb_shin")] -= 0.3
        self.assertEqual(self.go(tel("lb_shin", load_pct=-35), q=Q, target=far).level, GOOD)
        self.b.soft(40)                                 # 40 % is all the servo can show now
        self.assertEqual(self.go(tel("lb_shin", load_pct=-35), q=Q, target=far).level, REST)
        self.b.clear_jam()                              # keeps the limit
        self.assertEqual(self.go(tel("lb_shin", load_pct=-35), q=Q, target=far).level, REST)
        self.b.clear_jam()
        self.b.soft(100)
        self.assertEqual(self.go(tel("lb_shin", load_pct=-35), q=Q, target=far).level, GOOD)

    def test_no_jam_when_moving_close_or_not_pushing(self):
        k = JOINTS.index("lb_shin")
        far = list(Q)
        far[k] -= 0.3
        self.assertEqual(self.go(tel(load_pct=20), q=Q, target=far).level, GOOD)
        near = list(Q)
        near[k] -= 0.08
        self.assertEqual(self.go(tel(load_pct=90), q=Q, target=near).level, GOOD)
        for n in range(200):                            # follows 0.3 rad behind while moving at 0.5 rad/s
            q = list(Q)
            q[k] = -0.5 * n * 0.02
            tgt = list(q)
            tgt[k] -= 0.3
            self.assertEqual(self.go(tel(load_pct=90), 0.02, q=q, target=tgt).level, GOOD)


class Loop(unittest.TestCase):
    def run_loop(self, temp_at, seconds):
        """Phone at full forward; temp_at(t) is the temperature of one knee."""
        sup, body, out = Supervisor(range(1, 13), joint_names=JOINTS), BodyState(JOINTS), []
        target = Q
        for k in range(round(seconds / 0.02)):
            t = k * 0.02
            readings = tel("rb_shin", temp=temp_at(t))
            care = body.update(readings, t, q=target, target=target)
            state, cmd, why = sup.step(now=t, sensor_time=t, roll=0, pitch=0, telemetry=readings, q=target, target=target,
                                       phone_cmd=(0.3, 0, 0), phone_time=t, slow=care.slow, rest=care.rest)
            target = sup.sit_target or target
            out.append((t, state, cmd[0], why))
        return out

    def test_walk_slow_sit(self):
        out = self.run_loop(lambda t: 35 + 2 * t, 14)                      # 45 C at 5 s, 55 C at 10 s
        at = {round(t, 2): (s, v) for t, s, v, _ in out}
        self.assertEqual(at[4.0], (RUN, 0.3))
        self.assertEqual(at[8.5][0], RUN)
        self.assertTrue(0.15 < at[8.5][1] < 0.25, at[8.5])
        first = next(x for x in out if x[1] == SIT)
        self.assertAlmostEqual(first[0], 10.5, delta=0.6)                  # median lags half a window
        self.assertIn("오른쪽 뒤 무릎", first[3])
        self.assertEqual(out[-1][1], STOP)

    def test_defaults_change_nothing_and_bad_slow_stands(self):
        for kw, want in (({}, 0.3), (dict(slow=5.0), 0.3), (dict(slow=0.5), 0.15), (dict(slow=float("nan")), 0.0),
                         (dict(slow=None), 0.0), (dict(slow=-1.0), 0.0)):
            s = Supervisor(range(1, 13), joint_names=JOINTS)
            for k in range(200):
                t = k * 0.02
                st, cmd, _ = s.step(now=t, sensor_time=t, roll=0, pitch=0, telemetry=tel(), q=Q, target=Q,
                                    phone_cmd=(1.0, 0, 0), phone_time=t, **kw)
            self.assertEqual(st, RUN)
            self.assertAlmostEqual(cmd[0], want, msg=kw)


class Screen(unittest.TestCase):
    def test_log(self):
        with tempfile.TemporaryDirectory() as d:
            log = BodyLog(d, hz=10)
            b = BodyState(JOINTS)
            for k in range(500):                        # 10 s at 50 Hz -> 100 rows
                t = k * 0.02
                readings = tel(pos=2048, current_a=0.1)
                readings[12] = None
                log.write(t, readings, "RUN", b.update(readings, t))
            log.close()
            rows = list(csv.DictReader(log.path.read_text().splitlines()))
            self.assertAlmostEqual(len(rows), 100, delta=1)
            self.assertEqual((rows[50]["temp3"], rows[50]["pos1"], rows[50]["temp12"], rows[50]["state"]), ("35", "2048", "", "RUN"))
            self.assertEqual(json.loads(log.path.with_suffix(".json").read_text())["joints"]["3"], "lf_shin")
            self.assertEqual((log.dropped, log.error), (0, None))

    def test_phone_gets_the_body(self):
        src = CommandSource()
        httpd, token = serve(src, port=0, token="t", host="127.0.0.1")
        try:
            url = f"http://127.0.0.1:{httpd.server_address[1]}/state?k={token}"
            self.assertIsNone(json.loads(urllib.request.urlopen(url, timeout=2).read())["body"])
            b = BodyState()
            for k in range(10):
                b.update(tel("lf_shin", temp=50), k * 0.1)
            src.set_body(b.snapshot(), "demo")
            s = json.loads(urllib.request.urlopen(url, timeout=2).read())
            self.assertEqual((s["view"], s["body"]["hottest"], s["body"]["joints"]["lf_shin"]["t"]), ("demo", "lf_shin", 50))
        finally:
            httpd.shutdown()
            httpd.server_close()

    def test_demo_goes_through_all_levels(self):
        d, b = DemoServos(), BodyState()
        seen = []
        for k in range(600):
            level = b.update(d.read(k * 0.1), k * 0.1).level
            if not seen or seen[-1] != level:
                seen.append(level)
        self.assertEqual(seen, [GOOD, SLOW, REST, GOOD])

    def test_silent_servo_leaves_the_others_on_the_screen(self):
        class FakeBus:
            ids, calls, dead = [1, 2, 3, 4, 5, 6], 0, {3}

            def sync_read(self, ids):                   # like the SDK: ends at the first silent servo
                self.calls, out = self.calls + 1, {}
                for i in ids:
                    if i in self.dead:
                        break
                    out[i] = tel()[i]
                return out

        s, clock = RealServos({}), [0.0]
        s.now = lambda: clock[0]
        bus = FakeBus()
        s.buses = [bus]
        for t in (0.0, 0.1):                            # the first read finds it, the second leaves it out
            clock[0] = t
            self.assertEqual({i for i, v in s.read(0).items() if v}, {1, 2, 4, 5, 6})
        self.assertEqual(bus.calls, 3)
        bus.dead = set()
        clock[0] = 0.7
        self.assertEqual({i for i, v in s.read(0).items() if v}, {1, 2, 3, 4, 5, 6})


if __name__ == "__main__":
    unittest.main(verbosity=1)
