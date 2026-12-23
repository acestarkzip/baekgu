"""BAEKGU walking-loop safety supervisor: pure python, no hardware access, unit-tested.

Called once per 20 ms control step, BEFORE targets are written to the servos. Three outcomes:
  RUN    pass the (limited) phone command to the policy
  STAND  phone link lost or stale, an invalid phone command, or supply voltage below the limit but not
         long enough to stop: command forced to zero so the policy stands still
         (cutting torque while standing would drop the robot)
  STOP   latched hardware fault: the caller turns torque OFF on both buses and stops writing;
         only reset() by a person clears it
STOP rules: servo comm loss / temperature / voltage / sustained load (sts_bus/safety.py rules),
body tilt beyond max_tilt, a joint far from its target for too long (jam, fall, wrong
calibration), control loop overruns, a STOP press on the phone, and bad inputs: not exactly
12 joint values, NaN/inf in any input, or sensor readings older than sensor_timeout_s. Bad
inputs stop at once because comparisons with NaN are always false and would hide every other rule.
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
N_JOINTS = 12


def finite(values, n):
    """values as a list of n finite floats, or None if the count or any value is wrong."""
    try:
        out = [float(v) for v in values]
    except (TypeError, ValueError):
        return None
    return out if len(out) == n and all(map(math.isfinite, out)) else None


@dataclass
class SupervisorLimits:
    vx: tuple = (-0.2, 0.3)        # m/s (evaluated: forward 0.30, backward -0.20)
    vy: tuple = (-0.15, 0.15)      # m/s
    wz: tuple = (-0.8, 0.8)        # rad/s
    accel: tuple = (0.5, 0.5, 2.0)  # max change per second for vx, vy, wz
    cmd_timeout_s: float = 0.3     # phone silent longer than this -> STAND
    sensor_timeout_s: float = 0.1  # oldest joint/IMU/servo reading older than this -> STOP (preliminary)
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

    def _bad_input(self, now, sensor_time, roll, pitch, telemetry, q, target, loop_dt):
        if finite([now, sensor_time], 2) is None:
            return "시각 값이 잘못됨"
        if abs(now - sensor_time) > self.L.sensor_timeout_s:
            return f"센서 값이 오래됨 ({now - sensor_time:.2f}s)"
        if finite([roll, pitch], 2) is None:
            return "기울기 값이 잘못됨"
        if finite(q, N_JOINTS) is None:
            return f"관절 각도가 유효한 값 {N_JOINTS}개가 아님"
        if finite(target, N_JOINTS) is None:
            return f"관절 목표가 유효한 값 {N_JOINTS}개가 아님"
        if not isinstance(telemetry, dict):
            return "서보 상태 값이 잘못됨"
        if loop_dt is not None and finite([loop_dt], 1) is None:
            return "제어 루프 시간이 잘못됨"
        return None

    def step(self, *, now, sensor_time, roll, pitch, telemetry, q, target, phone_cmd, phone_time,
             phone_stop=False, loop_dt=None):
        """Returns (state, command for the policy, reason). q/target: same-order joint angles.
        sensor_time: when the OLDEST of the q, roll/pitch and telemetry readings was taken, on the
        same clock as now. Pass the real read time, never the time of this call."""
        if self.stopped:
            return STOP, [0.0, 0.0, 0.0], self.stopped
        L = self.L
        reason = None
        if phone_stop:
            reason = "휴대폰 정지 버튼"
        if not reason:
            reason = self._bad_input(now, sensor_time, roll, pitch, telemetry, q, target, loop_dt)
        if not reason:
            reason = self.servo.update(telemetry, now=sensor_time)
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
        # abs(): a time from the future means a wrong clock, and would never look stale
        if phone_time is None or not abs(now - phone_time) <= L.cmd_timeout_s:
            return STAND, self._limit([0.0, 0.0, 0.0]), "휴대폰 신호 없음: 제자리 서기"
        if self.servo.volt_low:         # walking draws the most: ease off while the supply is low
            return STAND, self._limit([0.0, 0.0, 0.0]), "전압 낮음: 제자리 서기"
        want = finite(phone_cmd, 3)
        if want is None:
            return STAND, self._limit([0.0, 0.0, 0.0]), "휴대폰 명령 값이 잘못됨: 제자리 서기"
        return RUN, self._limit(want), None
