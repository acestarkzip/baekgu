"""Pure-python safety rules for the BAEKGU servo buses (no hardware imports, unit-testable).

A cycle reads every expected servo. The monitor returns a stop reason when any rule trips;
the caller must then turn torque off on BOTH buses. Rules:
  * comm loss: a servo fails to answer for `max_missed` consecutive cycles (one lost bus
    trips this for all six of its servos at once)
  * over-temperature: temp >= max_temp_c
  * under/over-voltage: volt < min_volt or volt > max_volt
  * sustained load: |load| >= max_load_pct for `load_cycles` consecutive cycles
  * invalid telemetry: temp, volt or load missing, not a number, or NaN/inf (every comparison
    with NaN is false, so it would otherwise pass the rules above)
"""
import math
from dataclasses import dataclass, field


@dataclass
class Limits:
    max_temp_c: int = 60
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

    def update(self, readings):
        """readings: {id: telemetry dict or None}. Returns None or a stop-reason string."""
        L = self.limits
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
                return f"ID {i}: 온도 {t['temp']}°C ≥ {L.max_temp_c}°C"
            if not (L.min_volt <= t["volt"] <= L.max_volt):
                return f"ID {i}: 전압 {t['volt']:.1f}V (허용 {L.min_volt}~{L.max_volt}V)"
            if abs(t["load_pct"]) >= L.max_load_pct:
                self.loaded[i] += 1
                if self.loaded[i] >= L.load_cycles:
                    return f"ID {i}: 부하 {t['load_pct']:.0f}% 가 {L.load_cycles}회 연속"
            else:
                self.loaded[i] = 0
        return None
