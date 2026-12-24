"""Check before walking: BAEKGU lifts one leg at a time, moves its three joints a little and reads back what happened.
No hardware access, standard library only, unit-tested. A PWM servo answers nothing, so this needs the smart servos.

The robot stands on a flat floor. For each leg: the body shifts away from it, the foot goes up LIFT, each joint of that leg
makes a -AMP, +AMP move in the air and the foot comes down. About 20 s in all.
What is found, and from which reading:
  silent   the servo does not answer                                                                (no reading)
  weak     the joint covers much less than the commanded way                                        (angle)
  slow     the move takes too long: register 41 or 85 lost, measured 8-9 instead of 43-52 rad/s^2   (angle, time)
  wrong    a joint of the LIFTED leg moves, but the body leans: a standing leg moved. Two servos are
           swapped (ID or cable)                                                                    (IMU)
NOT found: play in horn, screws or linkage (the encoder sits in the servo, before the play), a joint that turns the wrong
way and two swapped joints inside one leg. A servo reaches its own target in all these cases, so the zero jig and
moving each leg by hand stay necessary. Tried for play: pushing one foot down and watching the body rise; calibration
errors of 0.03 rad change that as much as 0.1 rad of play, 6 of 12 healthy robots were called loose.

    check = SelfCheck()                       # joints in crawl_gait.JOINTS order
    check.start(target)                       # only while standing on four feet; target = last written targets
    every 20 ms:  target = check.step(now, q, roll, pitch) or gait.step(cmd)       # None when over; then clamp and write
    check.problems   {joint: (kind, Korean text)}      check.ok   True only after a complete check without problems
The caller keeps supervisor.step() running with a zero command, calls check.abort() when it leaves RUN/STAND, does not
walk while check.problems is not empty, and lets the gait start from the last target afterwards (start_from).
All limits are preliminary: they come from the simplified simulation, no loaded servo has been measured.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from statistics import mean

sys.path.insert(0, str(Path(__file__).resolve().parent))
from body_state import korean  # noqa: E402
from crawl_gait import HIP, JOINTS, LEGS, TX, YO, ik  # noqa: E402

HEIGHT, LIFT, AMP = 0.24, 0.02, 0.05                    # m, m, rad
SHIFT = (0.015, 0.025)                                  # m the body moves away from the lifted leg (x, y)
TAIL = 0.10                                             # s at the end of a part that count as "arrived"
KINDS = {"silent": "응답 없음", "weak": "덜 움직임", "slow": "느림", "wrong": "연결 확인"}


class CheckLimits:
    min_travel = 0.6                                    # part of the commanded 2 * AMP
    max_rise_s = 0.18                                   # command to 90 % of the way, delay included
    max_lean = 0.022                                    # rad; the body must stay still while the lifted leg moves
    stop_lean = 0.12                                    # rad; end the check at once: another leg was lifted


def pose(dx, dy, leg=None, dz=0.0):
    """12 targets: feet at the crawl stance, body moved by dx, dy; one foot dz higher (m)."""
    out = []
    for g in LEGS:
        yo = YO if g[0] == "l" else -YO
        out += ik(g, TX[g] - dx, yo - dy, -HEIGHT + (dz if g == leg else 0.0))
    return out


def plan():
    """[(name, seconds, targets, smooth)] of the whole check; name = (leg, what)."""
    parts = []
    for leg in LEGS:
        dx, dy = -math.copysign(SHIFT[0], HIP[leg][0]), -math.copysign(SHIFT[1], HIP[leg][1])
        up = pose(dx, dy, leg, LIFT)
        parts += [((leg, "shift"), 0.6, pose(dx, dy), True), ((leg, "still"), 0.3, pose(dx, dy), True), ((leg, "lift"), 0.5, up, True)]
        for part in ("shoulder", "thigh", "shin"):
            k = JOINTS.index(f"{leg}_{part}")
            for what, sign in (("low", -1), ("high", 1)):
                parts.append(((leg, part, what), 0.4, [x + sign * AMP * (i == k) for i, x in enumerate(up)], False))
        parts += [((leg, "back"), 0.2, up, True), ((leg, "down"), 0.5, pose(dx, dy), True),]
    return parts + [(("", "home"), 0.6, pose(0, 0), True)]


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class SelfCheck:
    def __init__(self, limits=None):
        self.L, self.plan = limits or CheckLimits(), plan()
        self.seconds = sum(p[1] for p in self.plan)
        self.active, self.ok, self.why = False, False, None
        self.problems, self.found, self.ends, self.k = {}, {}, {}, 0

    def start(self, target):
        self.active, self.ok, self.why = True, False, None
        self.problems, self.found, self.ends, self.k = {}, {}, {}, 0       # ends: name -> (q, roll, pitch) on arrival
        self.origin, self.t0, self.rows = [float(x) for x in target], None, []

    def abort(self, why):
        """The supervisor stopped, or the person did. An unfinished check never counts as passed."""
        if self.active:
            self.active, self.why = False, why

    def step(self, now, q, roll, pitch):
        """q: 12 angles in JOINTS order (None = no answer), roll, pitch: rad. Returns the 12 targets, None when over."""
        if not self.active:
            return None
        self.t0 = now if self.t0 is None else self.t0
        name, seconds, goal, smooth = self.plan[self.k]
        t = now - self.t0
        self.rows.append((t, list(q), roll, pitch))
        still = self.ends.get((name[0], "still"))
        if still and math.hypot(roll - still[1], pitch - still[2]) > self.L.stop_lean:
            self.problems[f"{name[0]}_{name[1] if len(name) == 3 else 'shin'}"] = ("wrong", "이 다리를 들었는데 몸이 크게 기울었어요")
            self.active = False
            return None
        if t >= seconds - 1e-6:
            self._arrived(name, seconds)
            self.origin, self.t0, self.rows, t = goal, now, [], 0.0
            self.k += 1
            if self.k == len(self.plan):
                self.active = False
                self.ok = len(self.found) == len(JOINTS) and not self.problems
                return None
            name, seconds, goal, smooth = self.plan[self.k]
        if not smooth:
            return list(goal)
        k = 0.5 - 0.5 * math.cos(math.pi * min(1.0, (t + 0.02) / seconds))
        return [a + (b - a) * k for a, b in zip(self.origin, goal)]

    def _arrived(self, name, seconds):
        rows = [r for r in self.rows if r[0] >= seconds - TAIL - 1e-6]
        angle = [[r[1][i] for r in rows if number(r[1][i])] for i in range(len(JOINTS))]
        self.ends[name] = [mean(a) if a else None for a in angle], mean(r[2] for r in rows), mean(r[3] for r in rows)
        if name[-1] == "high":
            self._judge_joint(f"{name[0]}_{name[1]}", self.ends[(name[0], name[1], "low")], self.ends[name])

    def _judge_joint(self, joint, low, high):
        L, k = self.L, JOINTS.index(joint)
        a, b = low[0][k], high[0][k]
        if a is None or b is None:
            self.found[joint] = None
            self.problems[joint] = ("silent", "값을 읽을 수 없어요")
            return
        travel, rise, last = (b - a) / (2 * AMP), None, None
        for t, q, _, _ in self.rows:
            if number(q[k]) and travel > 0:
                done = (q[k] - a) / (b - a)
                if done >= 0.9:                          # between two readings: straight line
                    rise = t if last is None else last[0] + (0.9 - last[1]) / (done - last[1]) * (t - last[0])
                    break
                last = t, done
        lean = math.hypot(high[1] - low[1], high[2] - low[2])
        self.found[joint] = dict(travel=travel, rise=rise, lean=lean)
        if lean > L.max_lean:
            self.problems[joint] = ("wrong", "든 다리를 움직였는데 몸이 기울었어요. 다른 다리의 서보와 바뀌었는지 봐 주세요")
        elif travel < L.min_travel:
            self.problems[joint] = ("weak", f"시킨 만큼의 {max(0.0, travel) * 100:.0f} %만 움직였어요")
        elif rise is None or rise > L.max_rise_s:
            self.problems[joint] = ("slow", f"{rise or 0:.2f}초 걸렸어요 (기준 {L.max_rise_s:.2f}초)")

    @property
    def note(self):
        """One line for the phone."""
        if self.active:
            leg = self.plan[self.k][0][0]
            return "점검 중" + (f" {LEGS.index(leg) + 1}/4: {korean(leg + '_shin').rsplit(' ', 1)[0]} 다리" if leg else ": 마무리")
        if self.why:
            return f"점검을 끝내지 못했어요: {self.why}"
        if self.problems:
            by = {}
            for j, (k, _) in self.problems.items():
                by.setdefault(k, []).append(korean(j))
            return "점검에서 문제를 찾아 걷지 않아요. " + " / ".join(f"{KINDS[k]}: {', '.join(js)}" for k, js in by.items())
        return "점검 통과: 서보 12개 모두 괜찮아요" if self.ok else ""

    def snapshot(self):
        return dict(active=self.active, ok=self.ok, note=self.note, problems={j: KINDS[k] for j, (k, _) in self.problems.items()})
