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
  * under/over-voltage: volt < min_volt or volt > max_volt
  * sustained load: |load| >= max_load_pct for `load_cycles` consecutive cycles
  * invalid telemetry: temp, volt or load missing, not a number, or NaN/inf (every comparison
    with NaN is false, so it would otherwise pass the rules above)
"""
import math
import time
from dataclasses import dataclass, field


@dataclass
class Limits:
    max_temp_c: int = 60
    temp_hold_s: float = 0.5    # real over-temperature builds over minutes; bad readings last ~1 ms
    temp_hold_n: int = 3        # and at least this many hot readings in a row
    min_volt: float = 10.5
    max_volt: float = 12.8
    max_load_pct: float = 80.0
    load_cycles: int = 20       # at 10 Hz = 2 s
    max_missed: int = 3


@dataclass
class SafetyMonitor:
    expected_ids: list
    limits: Limits = field(default_factory=Limits)

    def __post_init__(self):
        self.missed = {i: 0 for i in self.expected_ids}
        self.loaded = {i: 0 for i in self.expected_ids}
        self.hot_since = {i: None for i in self.expected_ids}
        self.hot_n = {i: 0 for i in self.expected_ids}
        self.temp_spikes = 0       # readings at/over the limit that did not last temp_hold_s

    def update(self, readings, now=None):
        """readings: {id: telemetry dict or None}. now: time of the readings in seconds
        (default time.monotonic()). Returns None or a stop-reason string."""
        L = self.limits
        now = time.monotonic() if now is None else now
        for i in self.expected_ids:
            t = readings.get(i)
            if t is None:
                self.missed[i] += 1
                if self.missed[i] >= L.max_missed:
                    return f"ID {i}: {self.missed[i]}회 연속 응답 없음 (통신 끊김)"
                continue
            self.missed[i] = 0
            try:
                valid = all(math.isfinite(t[k]) for k in ("temp", "volt", "load_pct"))
            except (KeyError, TypeError):
                valid = False
            if not valid:
                return f"ID {i}: 온도·전압·부하 값이 잘못됨"
            if t["temp"] >= L.max_temp_c:
                if self.hot_since[i] is None:
                    self.hot_since[i] = now
                    self.temp_spikes += 1
                self.hot_n[i] += 1
                if now - self.hot_since[i] >= L.temp_hold_s and self.hot_n[i] >= L.temp_hold_n:
                    return f"ID {i}: 온도 {t['temp']}°C ≥ {L.max_temp_c}°C 가 {now - self.hot_since[i]:.2f}초 지속"
            else:
                self.hot_since[i], self.hot_n[i] = None, 0
            if not (L.min_volt <= t["volt"] <= L.max_volt):
                return f"ID {i}: 전압 {t['volt']:.1f}V (허용 {L.min_volt}~{L.max_volt}V)"
            if abs(t["load_pct"]) >= L.max_load_pct:
                self.loaded[i] += 1
                if self.loaded[i] >= L.load_cycles:
                    return f"ID {i}: 부하 {t['load_pct']:.0f}% 가 {L.load_cycles}회 연속"
            else:
                self.loaded[i] = 0
        return None
