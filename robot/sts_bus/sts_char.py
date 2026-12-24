#!/usr/bin/env python3
"""BAEKGU STS3215 characterization logger (ONE servo per run). Plan: experiments/servo-arrival.

Every mode records position, speed, load, voltage, temperature and current as fast as the bus
allows to a CSV, prints a summary, and turns torque OFF on exit, Ctrl+C or any safety stop.
Modes that move or hold the servo ask for "yes" first.

  log    torque OFF, read only (turn the horn by hand, check the logger)          no motion
  speed  C1: swing between center +-deg at full speed, nothing on the horn         motion
  step   C2: step commands center -> +deg -> center -> -deg ..., nothing on horn   motion
  track  play a target file (degrees from the current position, 50 Hz), nothing on horn: how well the
         servo follows a gait, not just steps. File: experiments/low-speed-gait/bench_target.py    motion
  hold   C3/C4: hold the current position with torque ON; hang a known weight      holding
         on a 100 mm arm, log load/current/temp (C3 short, C4 --seconds 600)

Safety stops: temp >= --max-temp (60 C) on every sample for --temp-hold-s (single spikes are counted, not stopped), volt outside 10.5-12.8 V, 3 failed reads in a row,
|load| >= --max-load (80 %) on every sample for 1.5 s, position leaving center +- (deg + 10). --torque-limit caps output (0-1000 = 0-100%).
Before torque comes on, register 41 (acceleration) is written and read back; if it does not take the requested value the run
is refused, because a servo with a lost write follows like the factory setting (experiments/servo-arrival, 2026-12-23).
Next to every CSV a .json keeps the settings of that run, including the 41 and 85 values read from the servo.
Needs: pip install feetech-servo-sdk   (module: scservo_sdk)

Examples
  python3 sts_char.py log   --id 3 --seconds 10
  python3 sts_char.py speed --id 3 --degrees 60 --cycles 3
  python3 sts_char.py step  --id 3 --degrees 10 --cycles 3 --torque-limit 500
  python3 sts_char.py track --id 2 --file ../../experiments/low-speed-gait/bench_target_crawl.csv --column thigh_deg
  python3 sts_char.py hold  --id 3 --seconds 30  --torque-limit 1000 --label C3_500g
  python3 sts_char.py hold  --id 3 --seconds 600 --torque-limit 1000 --label C4_knee
"""
import argparse
import csv
import json
import math
import os
import sys
import time

try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:  # keep --help and the analysis functions usable without the SDK
    PortHandler = PacketHandler = None
    COMM_SUCCESS = 0

# STS3215 control table
TORQUE_ENABLE, ACCEL, GOAL_POS, GOAL_SPEED, TORQUE_LIMIT = 40, 41, 42, 46, 48
MAX_ACCEL = 85  # Maximum_Acceleration (EEPROM), see max_accel.py
PRESENT_POS, PRESENT_SPEED, PRESENT_LOAD = 56, 58, 60
PRESENT_VOLT, PRESENT_TEMP, PRESENT_CURRENT = 62, 63, 69
STEPS = 4096
RAD_PER_STEP = 2 * math.pi / STEPS
LOAD_HOLD_S = 1.5       # same as safety.Limits.load_hold_s: before the servo's own overload protection (2 s)
FIELDS = ["t", "goal", "pos", "deg", "speed_raw", "vel_rad_s", "load_pct", "volt", "temp", "current_a"]


def signed(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


# ---------------------------------------------------------------- analysis (pure, unit-tested)
def unwrap_steps(pos):
    out, off = [], 0
    for k, p in enumerate(pos):
        if k and p - pos[k - 1] > STEPS / 2:
            off -= STEPS
        elif k and p - pos[k - 1] < -STEPS / 2:
            off += STEPS
        out.append(p + off)
    return out


def finite_velocity(t, pos, window_s=0.01):
    """rad/s from position samples: central difference over unwrapped steps, spanning at least
    window_s so that 1-step quantization at fast read rates does not dominate."""
    u = unwrap_steps(pos)
    n = len(u)
    v = [0.0] * n
    if n < 3:
        return v
    mean_dt = (t[-1] - t[0]) / (n - 1) if t[-1] > t[0] else window_s
    h = max(1, int(round(window_s / 2 / mean_dt)))
    for k in range(n):
        lo, hi = max(0, k - h), min(n - 1, k + h)
        dt = t[hi] - t[lo]
        v[k] = (u[hi] - u[lo]) * RAD_PER_STEP / dt if dt > 0 else 0.0
    return v


def analyze_speed(rows):
    """C1: peak and 95th-percentile |velocity| from positions; mean current while moving."""
    t, pos = [r["t"] for r in rows], [r["pos"] for r in rows]
    v = [abs(x) for x in finite_velocity(t, pos)]
    s = sorted(v)
    moving = [r for r, x in zip(rows, v) if x > 0.5]
    dt = [b - a for a, b in zip(t, t[1:])]
    return dict(samples=len(rows), rate_hz=round(1 / (sum(dt) / len(dt)), 1) if dt else 0,
                vel_peak_rad_s=round(s[-1], 3) if s else 0, vel_p95_rad_s=round(s[int(0.95 * (len(s) - 1))], 3) if s else 0,
                current_moving_mean_a=round(sum(abs(r["current_a"]) for r in moving) / len(moving), 3) if moving else 0)


def analyze_steps(rows):
    """C2: per step (goal change) first-move time (> 2 steps from the start), delay to 10%,
    rise 10-90%, overshoot %, settle error (steps)."""
    out = []
    k = 1
    while k < len(rows):
        if rows[k]["goal"] != rows[k - 1]["goal"]:
            g0, g1, t0 = rows[k - 1]["goal"], rows[k]["goal"], rows[k]["t"]
            start = rows[k - 1]["pos"]
            j = k
            while j + 1 < len(rows) and rows[j + 1]["goal"] == g1:
                j += 1
            seg = rows[k:j + 1]
            span = g1 - start
            if abs(span) >= 5:
                frac = [(r["pos"] - start) / span for r in seg]
                tm = next((r["t"] for r in seg if abs(r["pos"] - start) > 2), None)
                t10 = next((r["t"] for r, f in zip(seg, frac) if f >= 0.1), None)
                t90 = next((r["t"] for r, f in zip(seg, frac) if f >= 0.9), None)
                over = max(frac) - 1.0
                out.append(dict(from_goal=g0, to_goal=g1, first_move_s=round(tm - t0, 4) if tm else None,
                                delay_10_s=round(t10 - t0, 4) if t10 else None,
                                rise_10_90_s=round(t90 - t10, 4) if (t10 and t90) else None,
                                overshoot_pct=round(max(over, 0) * 100, 1),
                                final_error_steps=seg[-1]["pos"] - g1))
            k = j + 1
        else:
            k += 1
    return out


def sustained_temps(rows, hold_s=0.5):
    """Temperature that held for hold_s: the minimum reading over the last hold_s at each sample
    (sliding-window min, O(n)). Removes the 1-3 sample (~0.5-1 ms) readings of 47-150 C seen while
    moving on 2026-12-22, which never appeared with torque off (41,189 samples, none over 45 C)."""
    from collections import deque
    out, q = [], deque()
    for k, r in enumerate(rows):
        while q and rows[q[-1]]["temp"] >= r["temp"]:
            q.pop()
        q.append(k)
        while rows[q[0]]["t"] < r["t"] - hold_s:
            q.popleft()
        out.append(rows[q[0]]["temp"])
    return out


def analyze_hold(rows, hold_s=0.5):
    """C3/C4: mean load and current over the last 5 s, temperature rise and time to +10 C / 60 C.
    Temperatures are the sustained values (see sustained_temps); temp_raw_max_c keeps the raw peak."""
    if not rows:
        return {}
    t_end = rows[-1]["t"]
    tail = [r for r in rows if r["t"] >= t_end - 5.0]
    temps = sustained_temps(rows, hold_s)
    head = sorted(r["temp"] for r in rows if r["t"] <= rows[0]["t"] + hold_s)
    T0 = head[len(head) // 2]
    t_plus10 = next((r["t"] for r, T in zip(rows, temps) if T >= T0 + 10), None)
    t_60 = next((r["t"] for r, T in zip(rows, temps) if T >= 60), None)
    return dict(duration_s=round(t_end, 1), load_pct_last5s=round(sum(r["load_pct"] for r in tail) / len(tail), 1),
                current_a_last5s=round(sum(abs(r["current_a"]) for r in tail) / len(tail), 3),
                temp_start_c=T0, temp_end_c=temps[-1], temp_max_c=max(temps),
                temp_raw_max_c=max(r["temp"] for r in rows),
                time_to_plus10c_s=round(t_plus10, 1) if t_plus10 is not None else None,
                time_to_60c_s=round(t_60, 1) if t_60 is not None else None,
                pos_drift_steps=rows[-1]["pos"] - rows[0]["pos"])


def load_targets(path, column, max_deg=45.0, max_jump=8.0):
    """track file -> (times, degrees from the start position). Refuses anything that would make the servo
    jump, run far or stop away from the start: ValueError with the reason."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows or "t_s" not in rows[0] or column not in rows[0]:
        raise ValueError(f"t_s, {column} 열이 필요해요 (있는 열: {', '.join(rows[0]) if rows else '없음'})")
    t, deg = [float(r["t_s"]) for r in rows], [float(r[column]) for r in rows]
    if not all(math.isfinite(x) for x in t + deg):
        raise ValueError("숫자가 아닌 값이 있어요")
    if len(t) < 2 or t[0] != 0 or not all(0.005 <= b - a <= 0.1 for a, b in zip(t, t[1:])):
        raise ValueError("시간은 0에서 시작하고 간격이 0.005~0.1초여야 해요")
    if abs(deg[0]) > 1 or abs(deg[-1]) > 1:
        raise ValueError("처음과 끝이 시작 위치(0°)여야 해요")
    if max(map(abs, deg)) > max_deg:
        raise ValueError(f"최대 {max(map(abs, deg)):.1f}° (한도 ±{max_deg:.0f}°)")
    jump = max(abs(b - a) for a, b in zip(deg, deg[1:]))
    if jump > max_jump:
        raise ValueError(f"한 번에 {jump:.1f}° 뛰어요 (한도 {max_jump:.0f}°)")
    return t, deg


# ---------------------------------------------------------------- hardware
class Servo:
    def __init__(self, port, baud, sid):
        if PortHandler is None:
            sys.exit("scservo_sdk가 없어요: pip install feetech-servo-sdk")
        self.port, self.ph, self.id = PortHandler(port), PacketHandler(0), sid
        if not self.port.openPort() or not self.port.setBaudRate(baud):
            sys.exit(f"포트를 열 수 없어요: {port} (경로, 권한, 보드레이트 확인)")

    def w1(self, a, v):
        return self.ph.write1ByteTxRx(self.port, self.id, a, v)[0] == COMM_SUCCESS

    def w2(self, a, v):
        return self.ph.write2ByteTxRx(self.port, self.id, a, v)[0] == COMM_SUCCESS

    def r1(self, a):
        """One-byte register read; None on failure."""
        try:
            v, res, _ = self.ph.read1ByteTxRx(self.port, self.id, a)
        except (AttributeError, IndexError, TypeError, ValueError):
            return None
        return v if res == COMM_SUCCESS else None

    def read(self):
        """One block read of 56..70 (pos, speed, load, volt, temp, ..., current). None on failure."""
        try:
            data, res, _ = self.ph.readTxRx(self.port, self.id, PRESENT_POS, PRESENT_CURRENT + 2 - PRESENT_POS)
        except (IndexError, TypeError, ValueError):  # empty "success" reply: counts as a missed read
            return None
        if res != COMM_SUCCESS or not data or len(data) < PRESENT_CURRENT + 2 - PRESENT_POS:
            return None
        w = lambda a: data[a - PRESENT_POS] | (data[a - PRESENT_POS + 1] << 8)  # noqa: E731 (little endian)
        return dict(pos=w(PRESENT_POS), speed_raw=signed(w(PRESENT_SPEED), 15),
                    load_pct=signed(w(PRESENT_LOAD), 10) / 10.0, volt=data[PRESENT_VOLT - PRESENT_POS] / 10.0,
                    temp=data[PRESENT_TEMP - PRESENT_POS], current_a=signed(w(PRESENT_CURRENT), 15) * 0.0065)

    def torque_off(self):
        self.w1(TORQUE_ENABLE, 0)

    def close(self):
        self.port.closePort()


class Recorder:
    def __init__(self, servo, a, center):
        self.s, self.a, self.center = servo, a, center
        self.rows, self.missed, self.t0 = [], 0, time.time()
        self.stop_reason = None
        self.hot_since, self.temp_spikes, self.temp_spike_max = None, 0, None
        self.load_since = None
        self.settings = {}

    def sample(self, goal):
        r = self.s.read()
        if r is None:
            self.missed += 1
            if self.missed >= 3:
                self.stop_reason = "3회 연속 읽기 실패 (통신 끊김)"
            return None
        self.missed = 0
        r["t"] = time.time() - self.t0
        r["goal"] = goal
        r["deg"] = round(r["pos"] * 360 / STEPS, 2)
        self.rows.append(r)
        a = self.a
        if r["temp"] >= a.max_temp:
            if self.hot_since is None:
                self.hot_since = r["t"]
                self.temp_spikes += 1
            self.temp_spike_max = max(self.temp_spike_max or 0, r["temp"])
        else:
            self.hot_since = None
        if abs(r["load_pct"]) < a.max_load:
            self.load_since = None
        elif self.load_since is None:
            self.load_since = r["t"]
        if self.hot_since is not None and r["t"] - self.hot_since >= a.temp_hold_s:
            self.stop_reason = f"온도 {r['temp']}°C ≥ {a.max_temp}°C 가 {r['t'] - self.hot_since:.2f}초 지속"
        elif not (a.min_volt <= r["volt"] <= a.max_volt):
            self.stop_reason = f"전압 {r['volt']:.1f}V (허용 {a.min_volt}~{a.max_volt}V)"
        elif self.load_since is not None and r["t"] - self.load_since >= LOAD_HOLD_S:
            self.stop_reason = f"부하 {r['load_pct']:.0f}% 가 {r['t'] - self.load_since:.1f}초 지속 (한도 {a.max_load:.0f}%)"
        elif a.mode != "log" and abs(r["pos"] - self.center) > (a.degrees + 10) * STEPS / 360:
            self.stop_reason = f"위치가 허용 범위 밖 ({r['deg']:.1f}°)"
        return r

    def run_until(self, t_end, goal):
        while time.time() < t_end and not self.stop_reason:
            self.sample(goal)

    def save(self):
        v = finite_velocity([r["t"] for r in self.rows], [r["pos"] for r in self.rows]) if len(self.rows) > 2 else []
        for r, x in zip(self.rows, v):
            r["vel_rad_s"] = round(x, 4)
        os.makedirs(self.a.out, exist_ok=True)
        path = os.path.join(self.a.out, f"{time.strftime('%Y%m%d_%H%M%S')}_{self.a.mode}_id{self.a.id}_{self.a.label}.csv")
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.rows)
        keys = ("mode", "id", "label", "accel", "speed", "torque_limit", "degrees", "file", "column")
        with open(path[:-4] + ".json", "w") as f:
            json.dump({**{k: getattr(self.a, k) for k in keys}, **self.settings, "stop_reason": self.stop_reason},
                      f, ensure_ascii=False, indent=1)
        return path


def confirm(text):
    print(text + "  진행하려면 yes 입력:")
    if input().strip() != "yes":
        sys.exit("취소했어요.")


def set_accel(s, accel, tries=4):
    """Write register 41 and read it back. Returns (41 as read, 85 as read); 41 differs from accel if it never took.
    2026-12-23: in 24 track runs with --accel 254 (all 12 servos, register 85 = 254) 8 followed like ~47 rad/s^2 and
    16 like ~8 (factory level), even on the same servo; with this read-back all later runs were fast. Register 85 is
    returned because it caps 41 (2026-12-22: 41 read 50 after 254 was written while 85 was 50)."""
    got = None
    for _ in range(tries):
        s.w1(ACCEL, accel)
        time.sleep(0.01)
        got = s.r1(ACCEL)
        if got == accel:
            break
    return got, s.r1(MAX_ACCEL)


def enable_hold(s, a, center, rec=None):
    s.w2(TORQUE_LIMIT, a.torque_limit)
    got, cap = set_accel(s, a.accel)
    print(f"가속 레지스터: 41 요청 {a.accel} / 읽음 {got}, 85 = {cap}")
    if rec is not None:
        rec.settings = dict(reg41_read=got, reg85_read=cap)
    if got != a.accel:                      # torque is still off here
        sys.exit(f"가속 설정(41)이 {a.accel}로 바뀌지 않아 시작하지 않아요 (읽음 {got}, 85 = {cap}). "
                 "전원을 껐다 켜고 max_accel.py read로 85를 확인하세요.")
    s.w2(GOAL_SPEED, a.speed)
    s.w2(GOAL_POS, center)  # hold where it is, so enabling torque causes no jump
    s.w1(TORQUE_ENABLE, 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["log", "speed", "step", "track", "hold"])
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--id", type=int, required=True)
    p.add_argument("--seconds", type=float, default=10.0, help="log/hold duration")
    p.add_argument("--degrees", type=float, default=10.0, help="speed/step amplitude (max 90)")
    p.add_argument("--file", help="track: CSV with t_s and target columns")
    p.add_argument("--column", default="thigh_deg", help="track: which column of --file")
    p.add_argument("--cycles", type=int, default=3)
    p.add_argument("--dwell", type=float, default=1.5, help="s per step / per swing end")
    p.add_argument("--torque-limit", type=int, default=500, help="0-1000 (=0-100%%)")
    p.add_argument("--speed", type=int, default=0, help="goal speed step/s, 0 = servo maximum")
    p.add_argument("--accel", type=int, default=0, help="register 41; 0 is NOT max on C018 (measured ~19.5 rad/s^2), 254 = fastest (~30.5 rad/s^2 with reg 85 = 254, 2026-12-23)")
    p.add_argument("--max-temp", type=int, default=60)
    p.add_argument("--temp-hold-s", type=float, default=0.5,
                   help="stop only if temp stays >= --max-temp on every sample this long (bad readings last ~1 ms)")
    p.add_argument("--min-volt", type=float, default=10.5)
    p.add_argument("--max-volt", type=float, default=12.8)
    p.add_argument("--max-load", type=float, default=80.0, help="percent; stop when held for 1.5 s")
    p.add_argument("--label", default="run")
    p.add_argument("--out", default="sts_char_logs")
    a = p.parse_args()
    a.degrees = max(1.0, min(a.degrees, 90.0))
    a.torque_limit = max(0, min(a.torque_limit, 1000))
    if a.mode == "track":                       # checked before the port is opened
        if not a.file:
            sys.exit("track에는 --file이 필요해요.")
        try:
            times, degs = load_targets(a.file, a.column)
        except (OSError, ValueError) as e:
            sys.exit(f"목표 파일을 쓸 수 없어요: {e}")
        a.degrees = max(1.0, max(map(abs, degs)))

    s = Servo(a.port, a.baud, a.id)
    rec = None
    try:
        s.torque_off()
        first = s.read()
        if first is None:
            sys.exit(f"ID {a.id}를 읽을 수 없어요.")
        center = first["pos"]
        print(f"ID {a.id}: {first['pos'] * 360 / STEPS:.1f}°  {first['volt']:.1f}V  {first['temp']}°C")
        rec = Recorder(s, a, center)
        d = int(a.degrees * STEPS / 360)
        if a.mode == "log":
            rec.run_until(time.time() + a.seconds, -1)
        elif a.mode in ("speed", "step"):
            if center - d < 0 or center + d > STEPS - 1:
                sys.exit("현재 위치에서 ±각도가 0~4095 범위를 넘어요. 혼을 가운데 근처로 돌린 뒤 다시 하세요.")
            confirm(f"{a.mode}: 현재 위치 ±{a.degrees}°, 토크 상한 {a.torque_limit / 10:.0f}%, {a.cycles}회. "
                    "혼에 아무것도 달지 않았고 손이 떨어져 있나요?")
            enable_hold(s, a, center, rec)
            rec.run_until(time.time() + 0.5, center)
            goals = [center + d, center - d] if a.mode == "speed" else [center + d, center, center - d, center]
            for _ in range(a.cycles):
                for g in goals:
                    s.w2(GOAL_POS, g)
                    rec.run_until(time.time() + a.dwell, g)
            s.w2(GOAL_POS, center)
            rec.run_until(time.time() + a.dwell, center)
        elif a.mode == "track":
            if center - d < 0 or center + d > STEPS - 1:
                sys.exit("현재 위치에서 ±각도가 0~4095 범위를 넘어요. 혼을 가운데 근처로 돌린 뒤 다시 하세요.")
            confirm(f"track: {os.path.basename(a.file)} {a.column}, 현재 위치 {min(degs):+.1f}~{max(degs):+.1f}°, "
                    f"{times[-1]:.1f}초, 토크 상한 {a.torque_limit / 10:.0f}%. 혼에 아무것도 달지 않았고 손이 떨어져 있나요?")
            enable_hold(s, a, center, rec)
            rec.run_until(time.time() + 0.5, center)
            t0 = time.time()
            for k, x in enumerate(degs):
                if rec.stop_reason:             # no further goals after a safety stop
                    break
                g = center + round(x * STEPS / 360)
                s.w2(GOAL_POS, g)
                rec.run_until(t0 + (times[k + 1] if k + 1 < len(times) else times[-1] + 0.5), g)
        else:  # hold
            confirm(f"hold: 현재 위치를 토크 상한 {a.torque_limit / 10:.0f}%로 {a.seconds:.0f}초 유지. "
                    "팔과 추가 떨어져도 다치지 않게 고정했나요?")
            enable_hold(s, a, center, rec)
            rec.run_until(time.time() + a.seconds, center)
    except KeyboardInterrupt:
        print("\n중단했어요.")
    finally:
        s.torque_off()
        s.close()
        print("토크 OFF")
    if rec is None or not rec.rows:
        return
    if rec.stop_reason:
        print(f"안전 정지: {rec.stop_reason}")
    spikes = rec.temp_spikes - (1 if rec.stop_reason and rec.stop_reason.startswith("온도") else 0)
    if spikes:
        print(f"온도 튐: 한계 이상이 {a.temp_hold_s}초 미만으로 끝난 구간 {spikes}번 (원시 최고 {rec.temp_spike_max}°C), 정지 안 함")
    path = rec.save()
    summary = {"log": analyze_speed, "speed": analyze_speed, "track": analyze_speed,
               "hold": lambda rows: analyze_hold(rows, a.temp_hold_s)}.get(a.mode)
    print(f"저장: {path}  ({len(rec.rows)} samples)")
    if a.mode == "step":
        for x in analyze_steps(rec.rows):
            print(x)
        print(analyze_speed(rec.rows))
    else:
        print(summary(rec.rows))
    if a.mode == "track" and not rec.stop_reason:
        print(f"추종 분석 (저장소 루트에서): python3 experiments/low-speed-gait/bench_target.py compare --log {os.path.abspath(path)}")
    if rec.stop_reason:
        sys.exit(1)


if __name__ == "__main__":
    main()
