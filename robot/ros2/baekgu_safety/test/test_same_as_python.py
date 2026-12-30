"""The C++ command guard against robot/deploy/supervisor.py on the same inputs. Needs g++, no ROS: python3 test_same_as_python.py"""
import math
import random
import subprocess
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG.parents[1] / "deploy"))
from crawl_gait import JOINTS  # noqa: E402
from supervisor import Supervisor  # noqa: E402

NAN, INF = math.nan, math.inf
Q = [0.0, 0.35, -0.52] * 4
WHY = {None: "none", "휴대폰 신호 없음": "link_lost", "휴대폰 명령 값": "bad_command", "휴대폰 정지 버튼": "stop_button",
       "휴대폰 신호가": "link_gone", "휴대폰 즉시 차단": "cut", "시각 값": "bad_time", "센서 값이 오래됨": "stale_sensor",
       "기울기 값": "bad_tilt", "제어 루프 시간": "bad_loop_time", "몸 기울기": "tilt", "제어 루프 지연": "overrun"}


def code(why):
    return "none" if why is None else next(v for k, v in WHY.items() if k and why.startswith(k))


def python_step(s, r):
    now, seen, roll, pitch, vx, vy, wz, sent, stop, cut, loop, slow = r
    state, cmd, why = s.step(now=now, sensor_time=seen, roll=roll, pitch=pitch, telemetry={}, q=Q, target=Q, phone_cmd=(vx, vy, wz),
                             phone_time=None if sent == -999 else sent, phone_stop=bool(stop), phone_cut=bool(cut),
                             loop_dt=None if loop == -999 else loop, slow=slow)
    return state, code(why), *cmd


def episode(rng):
    """Up to 20 s of 20 ms steps: a changing command, link gaps, and in most episodes one fault."""
    rows, t, sent, gap, cmd = [], rng.uniform(0, 50), -999, 0, (0.0, 0.0, 0.0)
    fault = rng.choice(["", "", "long gap", "stop", "cut", "tilt", "stale", "loop", "nan"])
    at, steps = rng.randrange(20, 400), 1000 if rng.random() < 0.3 else 500
    for k in range(steps):
        t += 0.02
        if rng.random() < 0.02:
            cmd = tuple(rng.uniform(-1, 1) for _ in range(3))
        if gap == 0 and rng.random() < 0.01:
            gap = rng.randrange(5, 60)
        if fault == "long gap" and k == at:
            gap = 600
        gap = max(0, gap - 1)
        if not gap:
            sent = t - rng.uniform(0, 0.05)
        row = [t, t - 0.01, rng.gauss(0, 0.05), rng.gauss(0, 0.05), *cmd, sent, 0, 0, 0.02, rng.choice([1.0, 1.0, 0.5])]
        if fault == "stop" and k == at:
            row[8] = 1
        if fault == "cut" and k == at:
            row[9] = 1
        if fault == "tilt" and k == at:
            row[rng.choice([2, 3])] = rng.choice([-0.61, 0.61, 0.59])
        if fault == "stale" and k == at:
            row[1] = t + rng.choice([-0.11, 0.11, -0.09])
        if fault == "loop" and at <= k < at + rng.choice([4, 5, 6]):
            row[10] = 0.05
        if fault == "nan" and k >= at and rng.random() < 0.1:
            row[rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 10, 11])] = rng.choice([NAN, INF, -INF])
        rows.append(row)
    return rows


class T(unittest.TestCase):
    def test_same_as_python(self):
        rng = random.Random(0)
        episodes = [episode(rng) for _ in range(400)]
        with tempfile.TemporaryDirectory() as d:
            exe = Path(d) / "replay"
            subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{PKG / 'include'}", str(PKG / "src/command_guard.cpp"),
                            str(PKG / "test/replay.cpp"), "-o", str(exe)], check=True)
            text = "\n".join("\n".join(["reset", *(" ".join(repr(float(x)) for x in r) for r in e)]) for e in episodes)
            got = subprocess.run([exe], input=text, capture_output=True, text=True, check=True).stdout.splitlines()
        lines, seen = iter(got), Counter()
        for n, e in enumerate(episodes):
            s = Supervisor([], joint_names=JOINTS)
            for k, r in enumerate(e):
                want, have = python_step(s, r), next(lines).split()
                self.assertEqual(want[:2], tuple(have[:2]), f"episode {n} step {k}: {r}")
                for a, b in zip(want[2:], have[2:]):
                    self.assertAlmostEqual(a, float(b), delta=1e-12, msg=f"episode {n} step {k}: {r}")
                seen[want[:2]] += 1
        self.assertIsNone(next(lines, None))
        missing = set(WHY.values()) - {why for _, why in seen}
        self.assertFalse(missing, "the random inputs never reached these rules")
        print(f"{sum(seen.values())} steps equal; reached {dict(sorted((' '.join(k), v) for k, v in seen.items()))}")


if __name__ == "__main__":
    unittest.main()
