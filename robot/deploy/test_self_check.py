"""Offline tests of self_check.py with a very simple robot. Run: python3 test_self_check.py"""
import math

from crawl_gait import JOINTS, LEGS
from self_check import LIFT, SelfCheck, plan, pose
from servo_map import clamp_targets


class Robot:
    """Every joint follows its target with a limited speed; the body leans when a leg other than the lifted one moves."""
    def __init__(self, swap=None, slow=None, stuck=None, silent=None):
        self.q, self.swap, self.slow, self.stuck, self.silent = pose(0, 0), swap, slow, stuck, silent

    def step(self, target, check):
        goal = list(target)
        if self.swap:
            a, b = self.swap
            goal[a], goal[b] = goal[b], goal[a]
        before = list(self.q)
        for i, g in enumerate(goal):
            v = 0.0 if i == self.stuck else 0.008 if i == self.slow else 0.02
            self.q[i] += max(-v, min(v, g - self.q[i]))
        self.moved = [a - b for a, b in zip(self.q, before)]
        read = list(self.q)
        if self.swap:
            read[a], read[b] = read[b], read[a]
        if self.silent is not None:
            read[self.silent] = None
        return read


def run(robot, seconds=60, lean=0.0):
    c, t, q, roll = SelfCheck(), 0.0, list(robot.q), 0.0
    c.start(q)
    while c.active and t < seconds:
        target = c.step(t, q, roll, 0.0)
        if target is None:
            break
        q = robot.step(target, c)
        leg, single = c.plan[c.k][0][0], len(c.plan[c.k][0]) == 3
        if single:                                       # joints of standing legs that move lean the body
            roll += sum(m for j, m in zip(JOINTS, robot.moved) if j[:2] != leg) * 0.5
        else:
            roll = lean if c.plan[c.k][0][1] == "lift" else 0.0
        t += 0.02
    return c, t


def test_healthy_robot_passes_and_ends_where_it_started():
    c, t = run(Robot())
    assert c.ok and not c.problems and len(c.found) == 12 and "통과" in c.note, c.problems
    assert abs(t - c.seconds) < 1.0


def test_targets_stay_inside_the_leg_range_and_lift_one_foot():
    for name, _, goal, _ in plan():
        assert not clamp_targets(dict(zip(JOINTS, goal)))[1], name
    up, flat = pose(0, 0, "lf", LIFT), pose(0, 0)
    assert up[3:] == flat[3:] and up[:3] != flat[:3]


def test_no_jump_except_the_small_test_moves():
    c, t, q, last = SelfCheck(), 0.0, pose(0, 0), pose(0, 0)
    c.start(q)
    while True:
        target = c.step(t, last, 0.0, 0.0)
        if target is None:
            break
        limit = 0.101 if len(c.plan[c.k][0]) == 3 else 0.06
        assert max(abs(a - b) for a, b in zip(target, last)) < limit, c.plan[c.k][0]
        last, t = target, t + 0.02


def test_slow_stuck_silent():
    k = JOINTS.index("lb_thigh")
    for fault, kind in ((dict(slow=k), "slow"), (dict(stuck=k), "weak"), (dict(silent=k), "silent")):
        c, _ = run(Robot(**fault))
        assert not c.ok and c.problems["lb_thigh"][0] == kind and set(c.problems) == {"lb_thigh"}, (kind, c.problems)
        assert "왼쪽 뒤 허벅지" in c.note and c.snapshot()["problems"].keys() == {"lb_thigh"}


def test_swapped_servos_lean_the_body():
    a, b = JOINTS.index("rf_thigh"), JOINTS.index("rb_thigh")
    c, _ = run(Robot(swap=(a, b)))
    assert not c.ok and {c.problems["rf_thigh"][0], c.problems["rb_thigh"][0]} == {"wrong"}, c.problems


def test_big_lean_ends_the_check_at_once():
    c, t = run(Robot(), lean=0.2)
    assert not c.active and not c.ok and "wrong" in {k for k, _ in c.problems.values()} and t < 3


def test_abort_is_never_a_pass_and_a_new_start_forgets_it():
    c = SelfCheck()
    c.start(pose(0, 0))
    c.step(0.0, pose(0, 0), 0.0, 0.0)
    c.abort("휴대폰 정지 버튼")
    assert c.step(0.02, pose(0, 0), 0.0, 0.0) is None and not c.ok and "정지 버튼" in c.note
    c.start(pose(0, 0))
    assert c.active and c.why is None and "왼쪽 앞 다리" in c.note
    assert math.isclose(sum(p[1] for p in c.plan), c.seconds) and len(LEGS) == 4


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("OK", name)
