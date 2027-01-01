"""BAEKGU walking-loop safety supervisor: no hardware access, unit-tested.

Called once per 20 ms control step, BEFORE targets are written to the servos. Four outcomes:
  RUN    pass the (limited) phone command to the policy
  STAND  phone link lost or stale, or an invalid phone command: command forced to zero so the policy stands still
         (cutting torque while standing would drop the robot)
  SIT    latched controlled stop: the robot stops walking, lowers itself on four feet, then STOP.
         While self.sit_target is None write the policy targets (command ramps to zero); once it is a
         list, write that instead. Cutting torque in mid-stride would drop the robot
  STOP   latched: the caller turns torque OFF on both buses and stops writing;
         only reset() by a person clears it
SIT rules (the servos still answer and hold): temperature, voltage outside 10.5-12.8 V for 0.5 s,
sustained load, a STOP press on the phone, a `rest` reason (body_state.py: a servo is hot or a joint is stuck), a servo that lost its settings (config_fault, e.g. register 41 back at 0
after a brownout: that leg would follow far too slowly), and a phone link gone for phone_lost_sit_s after it had
worked: standing on for ever only heats the servos and drains the battery. SIT needs joint_names; without them these
rules STOP, except the phone link, which then only stands.
STOP rules (at once, also during SIT): servo comm loss, voltage outside the hard limits, body tilt
beyond max_tilt, a joint far from its target for too long (jam, fall, wrong calibration), control
loop overruns, a second STOP press on the phone (phone_cut), and bad inputs: not exactly 12 joint
values, NaN/inf in any input, or sensor readings older than sensor_timeout_s. Bad inputs stop at
once because comparisons with NaN are always false and would hide every other rule.
The crouch stays inside the leg working range, which only lowers the hips from about 25 to 22 cm:
the belly does not reach the ground. This is not an emergency stop circuit.
Command limits: clamped to the first-demo ranges (inside what the policy was evaluated on)
and rate limited, so a phone glitch cannot step the command. `slow` (0..1, body_state.py) scales the clamped
command; it can only make the robot slower.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sts_bus"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from safety import Limits, SafetyMonitor  # noqa: E402
from servo_map import joint_axis  # noqa: E402

RUN, STAND, SIT, STOP = "RUN", "STAND", "SIT", "STOP"
N_JOINTS = 12
SIT_KINDS = ("volt", "temp", "load")      # safety.py rules that end in a controlled stop
# rad; inside servo_map.WORK_RANGE, foot stays under the same point as in the 0.35 / -0.52 stance (< 1 mm)
CROUCH = {"shoulder": 0.0, "thigh": 0.67, "knee": -1.12}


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
    phone_lost_sit_s: float = 10.0  # phone link lost this long after it had worked -> SIT (preliminary)
    sit_stand_s: float = 0.3       # four feet down at zero command before lowering
    sit_time_s: float = 1.2        # lowering; peak about 2 rad/s^2, far below the slowest servo setting (8.7)
    sit_hold_s: float = 0.2        # in the crouch before torque OFF
    # 3S pack: 12.6 V full + 0.3-0.4 V regeneration bump, and short sags, must not drop a walking robot
    servo: Limits = field(default_factory=lambda: Limits(volt_hold_s=0.5, volt_hold_n=3))


class Supervisor:
    def __init__(self, servo_ids, limits: SupervisorLimits | None = None, joint_names=None, crouch=CROUCH):
        """joint_names: the 12 names in the order of q and target; enables SIT. crouch: pose the SIT ends in (D2 leg by default)."""
        self.L = limits or SupervisorLimits()
        self.crouch = None if joint_names is None else [crouch[joint_axis(n)] for n in joint_names]
        if self.crouch is not None and len(set(joint_names)) != N_JOINTS:
            raise ValueError(f"joint_names must be {N_JOINTS} different joints")
        self.servo = SafetyMonitor(list(servo_ids), self.L.servo)
        self.reset()

    def reset(self):
        """Person-only: clear a latched STOP (after checking the robot)."""
        self.servo.__post_init__()
        self.stopped = None
        self.cmd = [0.0, 0.0, 0.0]
        self.track_t = 0.0
        self.overruns = 0
        self.sitting = None        # reason, once SIT has started
        self.sit_target = None     # joint targets to write instead of the policy's while lowering
        self._sit_zero_t = self._sit_t0 = self._sit_from = None
        self._phone_ok_t = None    # when the last usable phone command arrived

    def _sit(self, now, target):
        """One SIT step. Returns True when the robot is down."""
        L = self.L
        if any(self._limit([0.0, 0.0, 0.0])):                # still slowing down
            return False
        if self._sit_zero_t is None:
            self._sit_zero_t = now
        if now - self._sit_zero_t < L.sit_stand_s:
            return False
        if self._sit_t0 is None:
            self._sit_t0, self._sit_from = now, finite(target, N_JOINTS)
        u = min(1.0, (now - self._sit_t0) / L.sit_time_s)
        k = 0.5 - 0.5 * math.cos(math.pi * u)
        self.sit_target = [a + (b - a) * k for a, b in zip(self._sit_from, self.crouch)]
        return now - self._sit_t0 >= L.sit_time_s + L.sit_hold_s

    def _phone_ok(self, now, cmd, t):
        # abs(): a time from the future means a wrong clock, and would never look stale
        return t is not None and abs(now - t) <= self.L.cmd_timeout_s and finite(cmd, 3) is not None

    def _limit(self, want, slow=1.0):
        L = self.L
        out = []
        for k, (lo, hi) in enumerate((L.vx, L.vy, L.wz)):
            target = min(hi, max(lo, float(want[k]))) * slow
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
             phone_stop=False, phone_cut=False, loop_dt=None, config_fault=None,
             slow=1.0, rest=None):
        """Returns (state, command for the policy, reason). q/target: same-order joint angles, target = what
        was last written to the servos.
        sensor_time: when the OLDEST of the q, roll/pitch and telemetry readings was taken, on the
        same clock as now. Pass the real read time, never the time of this call.
        config_fault: reason text if a servo no longer reads back its settings (sts_bus start_problems), else None.
        slow, rest: body_state.Care.slow and .rest. A slow that is not a number counts as 0 (stand)."""
        if self.stopped:
            return STOP, [0.0, 0.0, 0.0], self.stopped
        L = self.L
        soft = "휴대폰 정지 버튼" if phone_stop else None      # ends in SIT
        hard = "휴대폰 즉시 차단" if phone_cut else None       # ends in STOP
        if not hard:
            hard = self._bad_input(now, sensor_time, roll, pitch, telemetry, q, target, loop_dt)
            if hard and phone_stop:
                hard = soft
        if not hard:
            why = self.servo.update(telemetry, now=sensor_time)
            if why and self.servo.kind in SIT_KINDS:
                soft = soft or why
            else:
                hard = why
        if not hard and (abs(roll) > L.max_tilt_rad or abs(pitch) > L.max_tilt_rad):
            hard = f"몸 기울기 roll {math.degrees(roll):.0f}°, pitch {math.degrees(pitch):.0f}°"
        if not hard:
            err = max(abs(a - b) for a, b in zip(q, target))
            self.track_t = self.track_t + L.dt if err > L.max_track_err_rad else 0.0
            if self.track_t >= L.track_err_time_s:
                hard = f"관절이 목표에서 {err:.2f} rad 벗어난 채 {self.track_t:.2f}s"
        if not hard and loop_dt is not None:
            self.overruns = self.overruns + 1 if loop_dt > 2 * L.dt else 0
            if self.overruns >= L.max_overruns:
                hard = f"제어 루프 지연 {self.overruns}회 연속 ({loop_dt * 1000:.0f} ms)"
        if not hard and config_fault:
            soft = soft or f"서보 설정이 바뀜: {config_fault}"
        if not hard and rest:
            soft = soft or str(rest)
        lost = self._phone_ok_t is not None and math.isfinite(now) and now - self._phone_ok_t >= L.phone_lost_sit_s
        if lost and self.crouch is not None and not self._phone_ok(now, phone_cmd, phone_time):
            soft = soft or f"휴대폰 신호가 {L.phone_lost_sit_s:.0f}초 넘게 없음"
        if soft and self.crouch is None:
            hard = hard or soft
        if not hard and (soft or self.sitting):
            self.sitting = self.sitting or soft
            if not self._sit(now, target):
                return SIT, list(self.cmd), self.sitting
            hard = self.sitting
        if hard:
            self.stopped = hard
            self.cmd = [0.0, 0.0, 0.0]
            self.sit_target = None
            return STOP, [0.0, 0.0, 0.0], hard
        # abs(): a time from the future means a wrong clock, and would never look stale
        if phone_time is None or not abs(now - phone_time) <= L.cmd_timeout_s:
            return STAND, self._limit([0.0, 0.0, 0.0]), "휴대폰 신호 없음: 제자리 서기"
        want = finite(phone_cmd, 3)
        if want is None:
            return STAND, self._limit([0.0, 0.0, 0.0]), "휴대폰 명령 값이 잘못됨: 제자리 서기"
        self._phone_ok_t = phone_time
        slow = finite([slow], 1)
        return RUN, self._limit(want, min(1.0, max(0.0, slow[0])) if slow else 0.0), None
