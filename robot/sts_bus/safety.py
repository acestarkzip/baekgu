"""Pure-python safety rules for the BAEKGU servo buses (no hardware imports, unit-testable).

A cycle reads every expected servo. The monitor returns a stop reason when any rule trips;
the caller must then turn torque off on BOTH buses. Rules:
  * comm loss: a servo fails to answer for `max_missed` consecutive cycles (one lost bus
    trips this for all six of its servos at once)
  * over-temperature: temp >= max_temp_c on EVERY reading for at least `temp_hold_s` seconds AND
    at least `temp_hold_n` readings. A reading below the limit restarts both. Evidence (2026-12-22,
    ID 2, 2 kHz log): while moving, bad readings of 47-150 C last 1-3 samples (~0.5-1 ms), sometimes
    a few ms apart; torque off, 41,189 samples had none over 45 C; the servo was cold to the touch.
    At the 10 Hz cycle 0.5 s means 6 hot readings in a row; temp_hold_n guards a slow or stalled
    loop where two readings far apart could both be bad.
  * under/over-voltage: volt outside min_volt..max_volt on every reading for `volt_hold_s` seconds
    (default 0: the first reading trips, as on the bench), or outside hard_min_volt..hard_max_volt once
  * sustained load: |load| >= max_load_pct on every reading for `load_hold_s` seconds AND at least
    `load_hold_n` readings. Seconds, not cycles: the 20-cycle rule meant 2 s at the 10 Hz of the bus
    tool but tripped after 0.38 s in the 50 Hz walking loop. 1.5 s is meant to act before the servo's
    own overload protection (public STS3215 register tables: 80 % for 2 s, then 20 % torque; the
    registers of our servos are not read yet)
  * invalid telemetry: temp, volt or load missing, not a number, or NaN/inf (every comparison
    with NaN is false, so it would otherwise pass the rules above)
"""
import math
import time
from dataclasses import dataclass, field


# stop reasons, most serious first
KINDS = ("comm", "invalid", "volt_hard", "volt", "temp", "load")


@dataclass
class Limits:
    max_temp_c: int = 60
    temp_hold_s: float = 0.5    # real over-temperature builds over minutes; bad readings last ~1 ms
    temp_hold_n: int = 3        # and at least this many hot readings in a row
    min_volt: float = 10.5
    max_volt: float = 12.8
    volt_hold_s: float = 0.0    # 0 = stop on the first reading outside min..max
    volt_hold_n: int = 1
    hard_min_volt: float = 9.0  # always stops at once (3.0 V per cell of a 3S pack; preliminary)
    hard_max_volt: float = 13.5  # always stops at once (servo limit register default 14.0 V; preliminary)
    max_load_pct: float = 80.0
    load_hold_s: float = 1.5
    load_hold_n: int = 3        # and at least this many readings in a row
    max_missed: int = 3


@dataclass
class SafetyMonitor:
    expected_ids: list
    limits: Limits = field(default_factory=Limits)

    def __post_init__(self):
        self.missed = {i: 0 for i in self.expected_ids}
        # rule -> id -> (time of the first bad reading, bad readings in a row)
        self.bad = {rule: {} for rule in ("temp", "volt", "load")}
        self.temp_spikes = 0       # readings at/over the limit that did not last temp_hold_s
        self.kind = None           # rule behind the last stop reason (KINDS)

    def _held(self, rule, i, is_bad, now, hold_s, hold_n):
        """Seconds the rule has been broken by every reading of servo i, or None while that is
        shorter than hold_s or fewer than hold_n readings. One good reading restarts both."""
        if not is_bad:
            self.bad[rule].pop(i, None)
            return None
        t0, n = self.bad[rule].get(i, (now, 0))
        self.bad[rule][i] = (t0, n + 1)
        return now - t0 if now - t0 >= hold_s and n + 1 >= hold_n else None

    def _check(self, i, t, now):
        """(kind, reason) for every rule servo i breaks now."""
        L = self.limits
        if t is None:
            self.missed[i] += 1
            if self.missed[i] >= L.max_missed:
                yield "comm", f"ID {i}: {self.missed[i]}회 연속 응답 없음 (통신 끊김)"
            return
        self.missed[i] = 0
        try:
            valid = all(math.isfinite(t[k]) for k in ("temp", "volt", "load_pct"))
        except (KeyError, TypeError):
            valid = False
        if not valid:
            yield "invalid", f"ID {i}: 온도·전압·부하 값이 잘못됨"
            return
        temp, volt, load = t["temp"], t["volt"], t["load_pct"]
        if temp >= L.max_temp_c and i not in self.bad["temp"]:
            self.temp_spikes += 1
        held = self._held("temp", i, temp >= L.max_temp_c, now, L.temp_hold_s, L.temp_hold_n)
        if held is not None:
            yield "temp", f"ID {i}: 온도 {temp}°C ≥ {L.max_temp_c}°C 가 {held:.2f}초 지속"
        if not L.hard_min_volt <= volt <= L.hard_max_volt:
            yield "volt_hard", f"ID {i}: 전압 {volt:.1f}V (즉시 정지 한계 {L.hard_min_volt}~{L.hard_max_volt}V)"
        held = self._held("volt", i, not L.min_volt <= volt <= L.max_volt, now, L.volt_hold_s, L.volt_hold_n)
        if held is not None:
            yield "volt", f"ID {i}: 전압 {volt:.1f}V 가 {held:.2f}초 지속 (허용 {L.min_volt}~{L.max_volt}V)"
        held = self._held("load", i, abs(load) >= L.max_load_pct, now, L.load_hold_s, L.load_hold_n)
        if held is not None:
            yield "load", f"ID {i}: 부하 {load:.0f}% 가 {held:.2f}초 지속"

    def update(self, readings, now=None):
        """readings: {id: telemetry dict or None}. now: time of the readings in seconds
        (default time.monotonic()). Returns None or a stop-reason string; self.kind names the rule.
        Every servo is checked on every call and the most serious rule wins (order of KINDS), so an
        overheated servo cannot hide a lost bus."""
        now = time.monotonic() if now is None else now
        trips = [x for i in self.expected_ids for x in self._check(i, readings.get(i), now)]
        if not trips:
            self.kind = None
            return None
        self.kind, reason = min(trips, key=lambda x: KINDS.index(x[0]))
        return reason
