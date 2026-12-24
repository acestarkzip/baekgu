"""What BAEKGU feels through its 12 smart servos: no hardware access, standard library only, unit-tested.

The inherited Yertle servos (PWM) take a command and answer nothing. The STS3215-C018 answers with position, load,
temperature, voltage and current. This module turns those answers into three things for the walking loop:
  BodyState   filtered state of every joint, a care level and a snapshot for the phone page
                GOOD  walk normally
                SLOW  a servo is warm or the supply is low: walk slower (`slow` scales the phone command)
                REST  a servo is hot, or a joint is stuck: `rest` is a reason for Supervisor.step(rest=...), which sits down
  JamWatch    a joint that pushes but does not move, far from its target
  BodyLog     every reading to CSV (sts_char_logs/, not in Git), written by a thread so a slow disk never delays the loop

    body = BodyState(JOINTS)                                  # order of q and target
    care = body.update(telemetry, now=t_read, q=q, target=target)
    state, cmd, why = supervisor.step(..., slow=care.slow, rest=care.rest)
    phone.set_body(body.snapshot())
    if not body.ready: do not turn torque on                  # after a REST: wait until it has cooled

It acts BEFORE safety.py (60 C, 10.5 V, 80 % load for 1.5 s) and replaces none of its rules.
Single readings are never trusted: moving servos return false temperatures up to 150 C for about 1 ms and single false
voltages (measured 2026-12-22/23), so temperature, voltage and load are medians over `window_s`.
Every threshold is preliminary: load and heating are not measured yet (C3, C4), and that walking slower cools a servo
is an assumption. `load` is the servo's own drive figure in percent, not a force sensor and not N.m.
"""
from __future__ import annotations

import csv
import json
import math
import queue
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from statistics import median

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sts_bus"))
from joints import ALL  # noqa: E402

GOOD, SLOW, REST = "GOOD", "SLOW", "REST"
ID_OF = {name: i for i, name in ALL.items()}
KO = {"lf": "왼쪽 앞", "rf": "오른쪽 앞", "lb": "왼쪽 뒤", "rb": "오른쪽 뒤", "shoulder": "어깨", "thigh": "허벅지", "shin": "무릎"}


def korean(joint):
    leg, part = joint.split("_")
    return f"{KO[leg]} {KO[part]}"


@dataclass
class CareLimits:
    window_s: float = 1.0          # median over this long ...
    min_n: int = 3                 # ... and at least this many readings, else the value is unknown
    slow_temp_c: float = 45.0      # slower from here, down to slow_min at rest_temp_c
    rest_temp_c: float = 55.0      # sit down; safety.py acts at 60, the servo itself at 70 (maker's data)
    resume_temp_c: float = 42.0    # after a REST the hottest servo must be below this
    low_volt: float = 10.8         # 3.6 V per cell of a 3S pack; safety.py acts at 10.5
    low_volt_clear: float = 11.1
    slow_min: float = 0.5          # slowest walk: half of the commanded speed
    jam_err_rad: float = 0.10      # all three for jam_time_s: far from the target,
    jam_load_pct: float = 40.0     # pushing,
    jam_move_rad: float = 0.03     # and not moving
    jam_time_s: float = 0.4


@dataclass
class Care:
    level: str
    slow: float                    # 0..1, multiplies the phone command
    rest: str | None               # reason for Supervisor.step(rest=...)
    note: str                      # one line for the phone


def _number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class JamWatch:
    def __init__(self, joints, limits=None):
        self.joints, self.L = list(joints), limits or CareLimits()
        self.hist = {j: deque() for j in self.joints}      # (time, angle) while far from the target and pushing
        self.cap_pct = 100.0                               # torque limit of the servos (register 48) in percent

    def update(self, q, target, load, now):
        """q, target: joint order given to __init__; load: {joint: percent or None}. Returns the stuck joints."""
        L, out = self.L, []
        push = min(L.jam_load_pct, 0.8 * self.cap_pct)     # with soft legs a stuck joint never reaches the usual load
        for j, a, b in zip(self.joints, q, target):
            h, f = self.hist[j], load.get(j)
            if not (_number(a) and _number(b) and _number(f)) or abs(a - b) < L.jam_err_rad or abs(f) < push:
                h.clear()
                continue
            h.append((now, a))
            while len(h) > 1 and now - h[1][0] >= L.jam_time_s:
                h.popleft()
            angles = [x for _, x in h]
            if now - h[0][0] >= L.jam_time_s - 1e-9 and max(angles) - min(angles) < L.jam_move_rad:
                out.append(j)
        return out


class BodyState:
    def __init__(self, joints=tuple(ALL.values()), limits=None):
        self.joints, self.L = list(joints), limits or CareLimits()
        if sorted(self.joints) != sorted(ALL.values()):
            raise ValueError("joints must be the 12 joint names of sts_bus/joints.py")
        self.hist = {j: deque() for j in self.joints}       # (time, temp, volt, load)
        self.jam = JamWatch(self.joints, self.L)
        self.now = None
        self.now_values = {j: None for j in self.joints}
        self.hot = self.low = False
        self.jammed = None                                  # joint name; latched until clear_jam()
        self.care = Care(GOOD, 1.0, None, "확인 중")

    def clear_jam(self):
        """Person-only, together with Supervisor.reset(), after looking at the leg. Heat is not cleared here: that REST
        ends by itself once the servos have cooled below resume_temp_c."""
        cap, self.jammed = self.jam.cap_pct, None
        self.jam = JamWatch(self.joints, self.L)
        self.jam.cap_pct = cap

    def soft(self, cap_pct):
        """Tell the jam rule that the torque limit of the servos changed (100 = none)."""
        self.jam.cap_pct = float(cap_pct)

    def update(self, telemetry, now, q=None, target=None):
        """telemetry: {servo id: dict(temp=, volt=, load_pct=, ...) or None}, now: when it was READ."""
        L = self.L
        self.now = now
        for j in self.joints:
            t, h = telemetry.get(ID_OF[j]), self.hist[j]
            if isinstance(t, dict) and all(_number(t.get(k)) for k in ("temp", "volt", "load_pct")):
                h.append((now, t["temp"], t["volt"], abs(t["load_pct"])))
            while h and now - h[0][0] > L.window_s:
                h.popleft()
            self.now_values[j] = (dict(temp=median(x[1] for x in h), volt=median(x[2] for x in h),
                                       load=median(x[3] for x in h)) if len(h) >= L.min_n else None)
        if q is not None and target is not None and self.jammed is None:
            raw = {j: (telemetry.get(ID_OF[j]) or {}).get("load_pct") for j in self.joints}
            stuck = self.jam.update(q, target, raw, now)
            self.jammed = stuck[0] if stuck else None
        self.care = self._judge()
        return self.care

    def _known(self):
        return {j: v for j, v in self.now_values.items() if v is not None}

    def _hottest(self):
        known = self._known()
        return max(known, key=lambda j: known[j]["temp"]) if known else None

    def volt(self):
        """Supply voltage: median over the servos, so one servo that reads wrong does not count."""
        known = self._known()
        return median(v["volt"] for v in known.values()) if known else None

    def _judge(self):
        L, hottest, volt = self.L, self._hottest(), self.volt()
        if hottest is not None:
            temp = self.now_values[hottest]["temp"]
            silent = len(self._known()) < len(self.joints)     # a hot servo that went silent has not cooled down
            self.hot = temp >= L.rest_temp_c or self.hot and (temp >= L.resume_temp_c or silent)
            self.low = volt < (L.low_volt_clear if self.low else L.low_volt)
        if self.jammed:
            why = f"{korean(self.jammed)} 관절이 걸림"
            return Care(REST, 0.0, why, why + ": 다리를 확인해 주세요")
        if self.hot and hottest is not None and temp >= L.resume_temp_c:
            why = f"{korean(hottest)} 서보 {temp:.0f}°C"
            return Care(REST, 0.0, why + ": 쉬기", f"{why}: {L.resume_temp_c:.0f}°C 아래로 식을 때까지 쉬어요")
        if self.hot:
            return Care(REST, 0.0, "뜨거운 서보의 온도를 읽을 수 없음", "뜨거웠던 서보의 온도를 읽을 수 없어요")
        slow, notes = 1.0, []
        if hottest is not None and temp >= L.slow_temp_c:
            u = (temp - L.slow_temp_c) / (L.rest_temp_c - L.slow_temp_c)
            slow = 1.0 - (1.0 - L.slow_min) * u
            notes.append(f"{korean(hottest)} 서보가 따뜻해요 ({temp:.0f}°C)")
        if self.low:
            slow = min(slow, L.slow_min)
            notes.append(f"전압이 낮아요 ({volt:.1f} V)")
        if notes:
            return Care(SLOW, slow, None, ", ".join(notes) + ": 천천히 걸어요")
        silent = len(self.joints) - len(self._known())
        return Care(GOOD, 1.0, None, f"서보 {silent}개 응답 없음" if silent else "좋아요")

    @property
    def ready(self):
        """True when torque may be turned on as far as heat, voltage and jams go: all 12 known, none resting."""
        return len(self._known()) == len(self.joints) and self.care.level != REST

    def snapshot(self):
        """Plain numbers for the phone page; unknown values are None (never NaN, which is not JSON)."""
        hottest, volt = self._hottest(), self.volt()
        cell = {j: None if v is None else dict(t=round(v["temp"]), l=round(v["load"])) for j, v in self.now_values.items()}
        return dict(level=self.care.level, note=self.care.note, slow=round(self.care.slow, 2), ready=self.ready,
                    volt=None if volt is None else round(volt, 1), hottest=hottest,
                    temp=None if hottest is None else round(self.now_values[hottest]["temp"]),
                    jammed=self.jammed, slow_temp=self.L.slow_temp_c, rest_temp=self.L.rest_temp_c, joints=cell)


class BodyLog:
    """CSV with one row per kept reading: raw values as read, so filtered values can always be recomputed."""
    KEYS = ("pos", "temp", "volt", "load_pct", "current_a")

    def __init__(self, folder="sts_char_logs", label="body", hz=10.0, meta=None):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        stem = f"{time.strftime('%Y%m%d_%H%M%S')}_{label}"
        self.path = folder / f"{stem}.csv"
        info = dict(meta or {}, started=time.strftime("%Y-%m-%dT%H:%M:%S%z"), hz=hz, joints=ALL)
        (folder / f"{stem}.json").write_text(json.dumps(info, ensure_ascii=False, indent=1), encoding="utf-8")
        self.period, self.next_t, self.dropped, self.error = 1.0 / hz, None, 0, None
        self.q = queue.Queue(maxsize=600)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def write(self, now, telemetry, state="", care=None):
        """Call every cycle; keeps `hz` rows per second. Never blocks and never raises: a full queue drops the row."""
        if self.next_t is not None and now < self.next_t - 1e-6:
            return
        self.next_t = now + self.period if self.next_t is None or now - self.next_t > self.period else self.next_t + self.period
        row = [round(now, 3), state, care.level if care else "", round(care.slow, 2) if care else ""]
        for i in ALL:
            t = telemetry.get(i) or {}
            row += [t.get(k, "") for k in self.KEYS]
        try:
            self.q.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        try:
            with open(self.path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["t", "state", "care", "slow"] + [f"{k}{i}" for i in ALL for k in self.KEYS])
                while (row := self.q.get()) is not None:
                    w.writerow(row)
                    if self.q.empty():
                        f.flush()
        except OSError as e:                                # disk full: walking goes on, the log does not
            self.error = str(e)

    def close(self):
        try:
            self.q.put(None, timeout=1.0)
        except queue.Full:
            pass
        self.thread.join(timeout=3.0)
