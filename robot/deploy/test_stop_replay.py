"""Offline tests of stop_replay.py. Run: python3 test_stop_replay.py"""
import json

from crawl_gait import JOINTS
from stop_replay import AFTER_S, BEFORE_S, HZ, StopReplay

GOOD = {i: dict(temp=35, volt=12.0, load_pct=-20.4) for i in range(1, 13)}


def fill(r, seconds, state="RUN", why=None, t0=0.0, far=None, telemetry=GOOD, **kw):
    for k in range(round(seconds * 50)):
        q = [0.1] * 12
        if far is not None:
            q[far] = 0.4
        r.add(t0 + k * 0.02, state, why, q, [0.1] * 12, telemetry, **kw)
    return t0 + seconds


def test_keeps_30_s_before_the_stop_and_freezes_after_it():
    r = StopReplay(JOINTS)
    t = fill(r, 45)
    assert not r.fresh and len(r.rows) <= BEFORE_S * HZ + 1
    t = fill(r, 1.5, "SIT", "관절이 걸림", t, suspect="rb_thigh")
    fill(r, 3, "STOP", "관절이 걸림", t)
    assert r.fresh
    d = r.take()
    assert not r.fresh and d["why"] == "관절이 걸림" and d["joint"] == "rb_thigh" and d["named"]
    assert abs(d["t"][0] + BEFORE_S) < 0.1 and 1.9 < d["t"][-1] < 2.2
    assert all(len(c) == len(d["t"]) for j in d["joints"].values() for c in j.values()) and set(d["joints"]) == set(JOINTS)
    n = len(r.rows)
    fill(r, 5, "STOP", "x", 60)
    assert len(r.rows) == n and not r.fresh                 # one replay per stop
    assert len(json.dumps(d)) < 500_000


def test_without_a_named_joint_the_farthest_one_is_shown():
    r = StopReplay(JOINTS)
    fill(r, 1, "STOP", "몸 기울기", fill(r, 3, far=7))
    d = r.take()
    assert d["joint"] == JOINTS[7] and not d["named"]


def test_missing_and_nan_readings_become_null():
    r = StopReplay(JOINTS)
    broken = dict(GOOD)
    broken[3] = None
    r.add(0.0, "STOP", "x", [float("nan")] * 12, [0.0] * 12, broken)
    r.add(1.0, "STOP", "x", [None] * 12, [0.0] * 12, broken)
    d = json.loads(json.dumps(r.take(), allow_nan=False))
    assert d["joints"][JOINTS[2]]["temp"] == [None, None] and d["joints"][JOINTS[0]]["q"] == [None, None]


def test_a_sit_that_never_ends_still_freezes_and_reset_starts_over():
    r = StopReplay(JOINTS)
    fill(r, AFTER_S + 0.1, "SIT", "x", fill(r, 2))
    assert r.fresh
    r.reset()
    assert not r.fresh and not r.rows
    fill(r, 1)
    assert len(r.rows) == HZ


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("OK", name)
