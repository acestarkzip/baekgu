"""Why did it stop? Keeps the last 30 s of every joint and freezes them when BAEKGU stops. No hardware access, standard
library only, unit-tested. A PWM servo answers nothing, so there would be nothing to look at.

    replay = StopReplay(JOINTS)
    every cycle, after supervisor.step():
        replay.add(now, state, why, q, target, telemetry, suspect=body.jammed)
        if replay.fresh: phone.set_replay(replay.take())         # once per stop; the phone page draws it (phone/replay.html)
    replay.reset()                                               # with Supervisor.reset(); the phone keeps the last replay

The stop is the moment SIT or STOP begins (time 0). Recording goes on until the robot is down, at most AFTER_S.
Load is the servo's own drive figure in percent, not a force sensor.
"""
from __future__ import annotations

import math
from collections import deque

BEFORE_S, AFTER_S, HZ = 30.0, 4.0, 25.0


def _round(x, n):
    return round(float(x), n) if isinstance(x, (int, float)) and math.isfinite(x) else None      # NaN is not JSON


class StopReplay:
    def __init__(self, joints, ids=None):
        self.joints = list(joints)
        self.ids = list(ids) if ids else list(range(1, len(self.joints) + 1))       # servo ID of each joint
        self.reset()

    def reset(self):
        self.rows, self.next_t = deque(), None
        self.stop_t = self.why = self.suspect = self.down_t = None
        self.done = self.fresh = False

    def add(self, now, state, why, q, target, telemetry, suspect=None):
        if self.done:
            return
        stopping = state in ("SIT", "STOP")
        if stopping and self.stop_t is None:
            self.stop_t, self.why, self.suspect = now, why or "", suspect
        if state == "STOP" and self.down_t is None:
            self.down_t = now
        if self.next_t is None or now >= self.next_t - 1e-6:
            self.next_t = now + 1 / HZ
            seen = [telemetry.get(i) or {} for i in self.ids]
            self.rows.append((now, [_round(x, 4) for x in q], [_round(x, 4) for x in target],
                              [_round(t.get("load_pct"), 0) for t in seen], [_round(t.get("temp"), 0) for t in seen]))
        first = (now if self.stop_t is None else self.stop_t) - BEFORE_S
        while self.rows and self.rows[0][0] < first - 1e-6:
            self.rows.popleft()
        if self.stop_t is not None and (now - self.stop_t >= AFTER_S or self.down_t is not None and now - self.down_t >= 0.5):
            self.done = self.fresh = True

    def _worst(self):
        """Without a named joint: the one farthest from its target in the last second before the stop."""
        far = {}
        for t, q, target, _, _ in self.rows:
            if self.stop_t - 1.0 <= t <= self.stop_t:
                for j, a, b in zip(self.joints, q, target):
                    if a is not None and b is not None:
                        far[j] = max(far.get(j, 0.0), abs(a - b))
        return max(far, key=far.get) if far else self.joints[0]

    def take(self):
        """The frozen replay as plain numbers: times in s from the stop, angles in rad, load in %, temperature in C."""
        self.fresh = False
        cols = {j: dict(q=[r[1][k] for r in self.rows], target=[r[2][k] for r in self.rows], load=[r[3][k] for r in self.rows],
                        temp=[r[4][k] for r in self.rows]) for k, j in enumerate(self.joints)}
        return dict(why=self.why, named=self.suspect is not None, joint=self.suspect or self._worst(),
                    t=[round(r[0] - self.stop_t, 2) for r in self.rows], joints=cols)
