"""BAEKGU walking-loop safety supervisor: pure python, no hardware access, unit-tested.

Called once per 20 ms control step, BEFORE targets are written to the servos. Three outcomes:
  RUN    pass the (limited) phone command to the policy
  STAND  phone link lost or stale: command forced to zero so the policy stands still
         (cutting torque while standing would drop the robot)
  STOP   latched hardware fault: the caller turns torque OFF on both buses and stops writing;
         only reset() by a person clears it
STOP rules: servo comm loss / temperature / voltage / sustained load (sts_bus/safety.py rules),
body tilt beyond max_tilt, a joint far from its target for too long (jam, fall, wrong
calibration), control loop overruns, and a STOP press on the phone.
Command limits: clamped to the first-demo ranges (inside what the policy was evaluated on)
and rate limited, so a phone glitch cannot step the command.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sts_bus"))
from safety import Limits, SafetyMonitor  # noqa: E402

RUN, STAND, STOP = "RUN", "STAND", "STOP"


@dataclass
class SupervisorLimits:
    vx: tuple = (-0.2, 0.3)        # m/s (evaluated: forward 0.30, backward -0.20)
    vy: tuple = (-0.15, 0.15)      # m/s
    wz: tuple = (-0.8, 0.8)        # rad/s
    accel: tuple = (0.5, 0.5, 2.0)  # max change per second for vx, vy, wz
    cmd_timeout_s: float = 0.3     # phone silent longer than this -> STAND
    max_tilt_rad: float = 0.6      # roll or pitch (about 34 deg) -> STOP
    max_track_err_rad: float = 0.5
    track_err_time_s: float = 0.3
    dt: float = 0.02
    max_overruns: int = 5          # consecutive steps longer than 2 * dt -> STOP
    servo: Limits = field(default_factory=Limits)


class Supervisor:
    def __init__(self, servo_ids, limits: SupervisorLimits | None = None):
        self.L = limits or SupervisorLimits()
        self.servo = SafetyMonitor(list(servo_ids), self.L.servo)
        self.reset()

    def reset(self):
        """Person-only: clear a latched STOP (after checking the robot)."""
        self.servo.__post_init__()
        self.stopped = None
        self.cmd = [0.0, 0.0, 0.0]
        self.track_t = 0.0
        self.overruns = 0

    def _limit(self, want):
        L = self.L
        out = []
        for k, (lo, hi) in enumerate((L.vx, L.vy, L.wz)):
            target = min(hi, max(lo, float(want[k])))
            step = L.accel[k] * L.dt
            out.append(self.cmd[k] + max(-step, min(step, target - self.cmd[k])))
        self.cmd = out
        return list(out)

    def step(self, *, now, roll, pitch, telemetry, q, target, phone_cmd, phone_time,
             phone_stop=False, loop_dt=None):
        """Returns (state, command for the policy, reason). q/target: same-order joint angles."""
        if self.stopped:
            return STOP, [0.0, 0.0, 0.0], self.stopped
        L = self.L
        reason = None
        if phone_stop:
            reason = "휴대폰 정지 버튼"
        if not reason:
            reason = self.servo.update(telemetry)
        if not reason and (abs(roll) > L.max_tilt_rad or abs(pitch) > L.max_tilt_rad):
            reason = f"몸 기울기 roll {math.degrees(roll):.0f}°, pitch {math.degrees(pitch):.0f}°"
        if not reason:
            err = max(abs(a - b) for a, b in zip(q, target))
            self.track_t = self.track_t + L.dt if err > L.max_track_err_rad else 0.0
            if self.track_t >= L.track_err_time_s:
                reason = f"관절이 목표에서 {err:.2f} rad 벗어난 채 {self.track_t:.2f}s"
        if not reason and loop_dt is not None:
            self.overruns = self.overruns + 1 if loop_dt > 2 * L.dt else 0
            if self.overruns >= L.max_overruns:
                reason = f"제어 루프 지연 {self.overruns}회 연속 ({loop_dt * 1000:.0f} ms)"
        if reason:
            self.stopped = reason
            self.cmd = [0.0, 0.0, 0.0]
            return STOP, [0.0, 0.0, 0.0], reason
        if phone_time is None or now - phone_time > L.cmd_timeout_s:
            return STAND, self._limit([0.0, 0.0, 0.0]), "휴대폰 신호 없음: 제자리 서기"
        return RUN, self._limit(phone_cmd), None
