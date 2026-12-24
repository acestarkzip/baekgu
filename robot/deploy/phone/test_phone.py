"""Offline tests for the phone server (local loopback only): python3 test_phone.py"""
import json
import sys
import unittest
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from phone_server import CommandSource, serve  # noqa: E402


class T(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = CommandSource()
        cls.httpd, cls.token = serve(cls.src, port=0, token="testtoken", host="127.0.0.1")
        cls.base = f"http://127.0.0.1:{cls.httpd.server_address[1]}"

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()

    def post(self, body, token="testtoken"):
        req = urllib.request.Request(f"{self.base}/cmd?k={token}", data=json.dumps(body).encode(), method="POST")
        return urllib.request.urlopen(req, timeout=2).status

    def test_page_needs_token(self):
        self.assertIn("백구", urllib.request.urlopen(f"{self.base}/?k=testtoken", timeout=2).read().decode())
        with self.assertRaises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"{self.base}/?k=wrong", timeout=2)
        self.assertEqual(e.exception.code, 403)
        with self.assertRaises(urllib.error.HTTPError):
            self.post({"vx": 0.3, "seq": 1}, token="wrong")

    def test_command_flow_and_stale_drop(self):
        self.src.seq = -1
        self.assertEqual(self.post({"vx": 0.2, "vy": 0.0, "wz": 0.5, "seq": 1000}), 200)
        cmd, t, stop = self.src.latest()
        self.assertEqual(cmd, (0.2, 0.0, 0.5))
        self.assertIsNotNone(t)
        self.post({"vx": -0.1, "seq": 999})           # older packet: ignored
        self.assertEqual(self.src.latest()[0], (0.2, 0.0, 0.5))

    def test_bad_values_rejected(self):
        with self.assertRaises(urllib.error.HTTPError) as e:
            self.post({"vx": 5.0, "seq": 10 ** 13})
        self.assertEqual(e.exception.code, 400)
        with self.assertRaises(urllib.error.HTTPError):
            self.post({"vx": "nan", "seq": 10 ** 13 + 1})

    def test_stop_latches(self):
        s = CommandSource()
        s.update({"stop": True, "seq": 1})
        s.update({"vx": 0.1, "stop": False, "seq": 2})
        self.assertTrue(s.latest()[2])
        self.assertFalse(s.cut)
        s.update({"stop": True, "cut": True, "seq": 3})      # second press on the page
        s.update({"seq": 4})
        self.assertTrue(s.cut)
        s.clear_stop()
        self.assertFalse(s.latest()[2] or s.cut)

    def test_stop_survives_old_seq_and_bad_values(self):
        for press in ({"stop": True}, {"stop": True, "cut": True}):
            s = CommandSource()
            s.update({"vx": 0.2, "seq": 2000})
            s.update({**press, "seq": 1999})               # second phone, clock behind
            self.assertEqual((s.latest()[2], s.cut), (True, "cut" in press))
            for bad in ({"vx": 9.0}, {"vx": "x"}, {"seq": "x"}):
                s = CommandSource()
                with self.assertRaises(ValueError):
                    s.update({**press, "seq": 1, **bad})
                self.assertEqual((s.latest()[2], s.cut), (True, "cut" in press), bad)

    def test_page_learns_what_is_latched(self):
        def ask(body):
            req = urllib.request.Request(f"{self.base}/cmd?k=testtoken", data=json.dumps(body).encode(), method="POST")
            a = json.loads(urllib.request.urlopen(req, timeout=2).read())
            return a["ok"], a["stop"], a["cut"]
        self.src.clear_stop()
        self.src.seq = -1
        self.assertEqual(ask({"seq": 1}), (True, False, False))
        self.assertEqual(ask({"seq": 0, "stop": True}), (True, True, False))
        self.assertEqual(ask({"seq": 2, "cut": True}), (True, True, True))
        self.src.clear_stop()
        self.assertEqual(ask({"seq": 3}), (True, False, False))

    def test_held_joystick_does_not_move_after_clear(self):
        s = CommandSource()
        s.update({"vx": 0.3, "stop": True, "seq": 1})
        s.clear_stop()
        self.assertEqual(s.latest()[0], (0.0, 0.0, 0.0))
        s.update({"vx": 0.3, "seq": 2})                # still held
        self.assertEqual(s.latest()[0], (0.0, 0.0, 0.0))
        s.update({"vx": 0.0, "seq": 3})                # released
        s.update({"vx": 0.3, "seq": 4})                # pushed again
        self.assertEqual(s.latest()[0], (0.3, 0.0, 0.0))

    def test_state_endpoint(self):
        self.src.set_state("STOP", "몸 기울기", [0, 0, 0])
        s = json.loads(urllib.request.urlopen(f"{self.base}/state?k=testtoken", timeout=2).read())
        self.assertEqual(s["state"], "STOP")

    def test_do_only_when_the_loop_offers_it(self):
        def do(what, token="testtoken"):
            r = urllib.request.Request(f"{self.base}/do?k={token}", data=json.dumps({"do": what}).encode(), method="POST")
            try:
                return urllib.request.urlopen(r, timeout=2).status
            except urllib.error.HTTPError as e:
                return e.code
        self.src.set_tools(None)
        self.assertEqual(do("check"), 400)
        self.assertEqual(self.src.take(), [])
        self.src.set_tools(dict(check=None, soft=False))
        self.assertEqual([do("check"), do("check"), do("soft"), do("fly"), do("soft", "wrong")], [200, 200, 200, 400, 403])
        self.assertEqual(self.src.take(), ["check", "soft"])
        self.assertEqual(self.src.take(), [])

    def test_replay(self):
        get = lambda path: urllib.request.urlopen(f"{self.base}/{path}?k=testtoken", timeout=2).read()  # noqa: E731
        self.assertIsNone(json.loads(get("replay.json")))
        self.assertFalse(json.loads(get("state"))["replay"])
        self.src.set_replay(dict(why="x"))
        self.assertEqual(json.loads(get("replay.json")), dict(why="x"))
        self.assertTrue(json.loads(get("state"))["replay"])
        self.assertIn("멈춘 이유", get("replay").decode())

    def test_with_supervisor(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from supervisor import RUN, STAND, Supervisor
        clock = [0.0]
        s = CommandSource(clock=lambda: clock[0])
        sup = Supervisor(range(1, 13))
        q = [0.0, 0.35, -0.52] * 4
        tel = {i: dict(temp=30, volt=12.0, load_pct=5.0) for i in range(1, 13)}
        s.update({"vx": 0.3, "seq": 1})
        cmd, t, stop = s.latest()
        st, c, _ = sup.step(now=0.02, sensor_time=0.02, roll=0, pitch=0, telemetry=tel, q=q, target=q,
                            phone_cmd=cmd, phone_time=t, phone_stop=stop)
        self.assertEqual(st, RUN)
        st, c, _ = sup.step(now=0.5, sensor_time=0.5, roll=0, pitch=0, telemetry=tel, q=q, target=q,
                            phone_cmd=cmd, phone_time=t, phone_stop=stop)
        self.assertEqual(st, STAND)                   # no packet for 0.5 s


if __name__ == "__main__":
    unittest.main(verbosity=1)
