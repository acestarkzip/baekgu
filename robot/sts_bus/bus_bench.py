#!/usr/bin/env python3
"""Whole-bus checks for the six servos on ONE Waveshare board, unloaded, no horns (2026-12-23).

  timing  NO MOTION. How long one control cycle takes on the bus: six separate block reads,
          one sync read, and sync write (goal = present position, torque stays OFF) + sync read.
          The policy runs at 50 Hz, so a cycle must fit well inside 20 ms.
  multi   ALL SIX MOVE AT ONCE: the 0.5 s trot targets (experiments/servo-arrival/sysid/trot.csv) at
          50 Hz with sync write, like the robot will. Shoulders hold 0, thighs follow thigh_deg, shins
          knee_deg; the right leg on the front board (left leg on the rear board) runs half a period
          later, as in a trot. Logs every cycle: bus time, each servo's goal/position, voltage, current.
          Purpose: supply voltage swing and total current when six servos move together.

    python3 bus_bench.py timing --port /dev/cu.usbmodem5C940839481 --ids 1,2,3,4,5,6
    python3 bus_bench.py multi  --port /dev/cu.usbmodem5C940839481 --ids 1,2,3,4,5,6 --file trot.csv

multi asks for "yes", sets register 41 = --accel (read back, rewritten up to 3 times), holds where each
servo is, then plays the file. Safety stop (torque OFF on all six): any voltage outside
--min-volt..--max-volt (single reading, same 10.5..12.8 V as sts_char.py), temperature >= --max-temp
held 0.5 s, 3 bus cycles in a row with a missing servo, or a servo more than 30 deg from its goal.
If the USB cable is pulled the tool cannot send torque OFF: the servos hold their last goal until
their power is removed (no servo-side watchdog is configured). CSV goes to sts_char_logs/.
"""
import argparse
import csv
import os
import sys
import time

try:
    from scservo_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler
except ImportError:
    PortHandler = PacketHandler = GroupSyncRead = GroupSyncWrite = None
    COMM_SUCCESS = 0

TORQUE_ENABLE, ACCEL, GOAL_POS, GOAL_SPEED, TORQUE_LIMIT = 40, 41, 42, 46, 48
PRESENT_POS, PRESENT_LOAD, PRESENT_VOLT, PRESENT_TEMP, PRESENT_CURRENT = 56, 60, 62, 63, 69
BLOCK = PRESENT_CURRENT + 2 - PRESENT_POS          # 56..70, same block as sts_char.py
STEPS = 4096
DEG = STEPS / 360.0
ROLE = {1: "shoulder", 2: "thigh", 3: "shin", 4: "shoulder", 5: "thigh", 6: "shin",
        7: "shoulder", 8: "thigh", 9: "shin", 10: "shoulder", 11: "thigh", 12: "shin"}
LATE = {4, 5, 6, 7, 8, 9}                          # rf on the front board, lb on the rear board
MAX_ERR_DEG = 30.0


def signed(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def stats(ms):
    s = sorted(ms)
    return dict(n=len(s), mean=round(sum(s) / len(s), 2), p95=round(s[int(0.95 * (len(s) - 1))], 2), max=round(s[-1], 2))


# ---------------------------------------------------------------- targets (pure, unit-tested)
def load_trot(path, dt=0.02, max_jump=8.0):
    """trot.csv -> list of per-cycle dicts {role: deg} for the in-phase and the late leg."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    thigh = [float(r["thigh_deg"]) for r in rows]
    knee = [float(r["knee_deg"]) for r in rows]
    half = int(round(0.25 / dt))
    n = len(rows) + half
    pad = lambda x, k: [0.0] * k + x + [0.0] * (n - len(x) - k)  # noqa: E731
    seq = {("thigh", False): pad(thigh, 0), ("shin", False): pad(knee, 0),
           ("thigh", True): pad(thigh, half), ("shin", True): pad(knee, half)}
    for k, v in seq.items():
        if abs(v[0]) > 1e-6 or abs(v[-1]) > 1e-6:
            raise ValueError(f"{k}: must start and end at 0")
        if max(abs(b - a) for a, b in zip(v, v[1:])) > max_jump:
            raise ValueError(f"{k}: jump > {max_jump} deg per cycle")
        if max(abs(x) for x in v) > 45:
            raise ValueError(f"{k}: beyond 45 deg")
    return n, seq


def target_deg(seq, sid, k):
    role = ROLE[sid]
    if role == "shoulder":
        return 0.0
    return seq[(role, sid in LATE)][k]


# ---------------------------------------------------------------- hardware
class Bus:
    def __init__(self, port, baud, ids):
        if PortHandler is None:
            sys.exit("scservo_sdk가 없어요: pip install feetech-servo-sdk")
        self.port, self.ph, self.ids = PortHandler(port), PacketHandler(0), ids
        if not self.port.openPort() or not self.port.setBaudRate(baud):
            sys.exit(f"포트를 열 수 없어요: {port}")
        self.gsr = GroupSyncRead(self.port, self.ph, PRESENT_POS, BLOCK)
        self.gsw = GroupSyncWrite(self.port, self.ph, GOAL_POS, 2)

    def w1(self, i, a, v):
        return self.ph.write1ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def w2(self, i, a, v):
        return self.ph.write2ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def r1(self, i, a):
        try:
            v, res, _ = self.ph.read1ByteTxRx(self.port, i, a)
        except (AttributeError, IndexError, TypeError, ValueError):
            return None
        return v if res == COMM_SUCCESS else None

    def read_one(self, i):
        try:
            data, res, _ = self.ph.readTxRx(self.port, i, PRESENT_POS, BLOCK)
        except (IndexError, TypeError, ValueError):
            return None
        return data if res == COMM_SUCCESS and data and len(data) >= BLOCK else None

    def sync_read(self, ids=None):
        """{id: dict} for the servos that answered in THIS call. The SDK stops at the first servo that does not answer
        and keeps the previous data of the ones after it, which would then look fresh: start from empty every time."""
        ids = self.ids if ids is None else ids
        self.gsr.clearParam()
        for i in ids:
            self.gsr.addParam(i)
        try:
            self.gsr.txRxPacket()
        except (IndexError, TypeError, ValueError):
            return {}
        out = {}
        for i in ids:
            if not self.gsr.isAvailable(i, PRESENT_POS, BLOCK):
                continue
            g = lambda a, n=2: self.gsr.getData(i, a, n)  # noqa: E731
            out[i] = dict(pos=g(PRESENT_POS), volt=g(PRESENT_VOLT, 1) / 10.0, temp=g(PRESENT_TEMP, 1),
                          load_pct=signed(g(PRESENT_LOAD), 10) / 10.0,
                          current_a=signed(g(PRESENT_CURRENT), 15) * 0.0065)
        return out

    def sync_write_goal(self, goals):
        self.gsw.clearParam()
        for i, v in goals.items():
            v = int(round(v)) % STEPS
            self.gsw.addParam(i, [v & 0xFF, (v >> 8) & 0xFF])
        return self.gsw.txPacket() == COMM_SUCCESS

    def torque_off_all(self):
        for _ in range(2):
            for i in self.ids:
                self.w1(i, TORQUE_ENABLE, 0)

    def close(self):
        self.port.closePort()


def cmd_timing(bus, a):
    first = bus.sync_read()
    if set(first) != set(bus.ids):
        sys.exit(f"응답 없는 서보: {sorted(set(bus.ids) - set(first))}")
    hold = {i: first[i]["pos"] for i in bus.ids}
    for i in bus.ids:                            # torque stays OFF: goal = present cannot move anything
        bus.w1(i, TORQUE_ENABLE, 0)
    res = {}
    for name in ("separate_reads", "sync_read", "sync_write+sync_read"):
        ms, miss = [], 0
        for _ in range(a.cycles):
            t0 = time.perf_counter()
            if name == "separate_reads":
                got = sum(bus.read_one(i) is not None for i in bus.ids)
            elif name == "sync_read":
                got = len(bus.sync_read())
            else:
                bus.sync_write_goal(hold)
                got = len(bus.sync_read())
            ms.append((time.perf_counter() - t0) * 1000)
            miss += len(bus.ids) - got
        res[name] = dict(stats(ms), missing_replies=miss)
        print(f"{name:22s} {res[name]}")
    print(f"({len(bus.ids)} servos, {a.cycles} cycles each, 1 Mbps; 20 ms = one policy step)")


def cmd_multi(bus, a):
    n, seq = load_trot(a.file)
    first = bus.sync_read()
    if set(first) != set(bus.ids):
        sys.exit(f"응답 없는 서보: {sorted(set(bus.ids) - set(first))}")
    start = {i: first[i]["pos"] for i in bus.ids}
    for i in bus.ids:
        print(f"  ID {i:2d} {ROLE[i]:8s} {'late' if i in LATE else 'early'}  {start[i] / DEG:6.1f}°  "
              f"{first[i]['volt']:.1f}V {first[i]['temp']}°C")
    print(f"multi: {len(bus.ids)}개 동시, 트롯 {n * 0.02:.1f}초, 토크 상한 {a.torque_limit / 10:.0f}%, 가속 {a.accel}. "
          "혼 없음, 서보끼리 떨어져 있고 손이 떨어져 있나요?  진행하려면 yes 입력:")
    if input().strip() != "yes":
        sys.exit("취소했어요.")
    for i in bus.ids:
        bus.w2(i, TORQUE_LIMIT, a.torque_limit)
        bus.w1(i, ACCEL, a.accel)
        got = bus.r1(i, ACCEL)
        for _ in range(3):
            if got == a.accel:
                break
            bus.w1(i, ACCEL, a.accel)
            time.sleep(0.01)
            got = bus.r1(i, ACCEL)
        bus.w2(i, GOAL_SPEED, 0)
        bus.w2(i, GOAL_POS, start[i])
        print(f"  ID {i:2d} 가속 레지스터 41 읽음 {got}")
    rows, reason, missing_run, hot_since = [], None, 0, None
    vmin, vmax = 99.0, 0.0
    try:
        for i in bus.ids:
            bus.w1(i, TORQUE_ENABLE, 1)
        t_start = time.perf_counter()
        for k in range(n):
            t_due = t_start + k * 0.02
            while time.perf_counter() < t_due:
                pass
            t0 = time.perf_counter()
            goals = {i: start[i] + target_deg(seq, i, k) * DEG for i in bus.ids}
            bus.sync_write_goal(goals)
            st = bus.sync_read()
            bus_ms = (time.perf_counter() - t0) * 1000
            row = dict(k=k, t=round(t0 - t_start, 4), bus_ms=round(bus_ms, 3))
            missing_run = missing_run + 1 if len(st) < len(bus.ids) else 0
            for i in bus.ids:
                g = goals[i]
                row[f"goal{i}"] = round(g, 1)
                if i in st:
                    s = st[i]
                    row.update({f"pos{i}": s["pos"], f"volt{i}": s["volt"], f"cur{i}": round(s["current_a"], 3),
                                f"temp{i}": s["temp"]})
                    vmin, vmax = min(vmin, s["volt"]), max(vmax, s["volt"])
                    if not a.min_volt <= s["volt"] <= a.max_volt:
                        reason = reason or f"전압 {s['volt']}V (ID {i}, 허용 {a.min_volt}~{a.max_volt}V)"
                    err = abs(((s["pos"] - g + STEPS / 2) % STEPS) - STEPS / 2) / DEG
                    if err > MAX_ERR_DEG:
                        reason = reason or f"ID {i} 목표와 {err:.0f}° 차이"
            hot = [i for i in st if st[i]["temp"] >= a.max_temp]
            hot_since = (hot_since or t0) if hot else None
            if hot_since and t0 - hot_since >= 0.5:
                reason = reason or f"온도 {a.max_temp}°C 이상 0.5초 (ID {hot})"
            if missing_run >= 3:
                reason = reason or "3 사이클 연속 응답 없는 서보"
            rows.append(row)
            if reason:
                break
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    finally:
        bus.torque_off_all()
        print(f"토크 OFF ({len(bus.ids)}개)")
    if reason:
        print(f"안전 정지: {reason}")
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, f"{time.strftime('%Y%m%d_%H%M%S')}_multi_{a.label}.csv")
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(f"저장: {path}  ({len(rows)} cycles)")
    print(summarize(rows, bus.ids, vmin, vmax))
    if reason:
        sys.exit(1)


def summarize(rows, ids, vmin, vmax):
    if not rows:
        return {}
    bus_ms = [r["bus_ms"] for r in rows]
    tot = [sum(r.get(f"cur{i}", 0.0) for i in ids) for r in rows]
    late = [r["t"] - r["k"] * 0.02 for r in rows]
    return dict(cycles=len(rows), volt_min=vmin, volt_max=vmax, bus_ms=stats(bus_ms),
                cycle_late_ms_max=round(max(late) * 1000, 2), overruns_20ms=sum(m > 20 for m in bus_ms),
                current_sum_mean_a=round(sum(tot) / len(tot), 3), current_sum_max_a=round(max(tot), 3))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["timing", "multi"])
    p.add_argument("--port", required=True)
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--ids", required=True, help="comma-separated, all on --port (e.g. 1,2,3,4,5,6)")
    p.add_argument("--cycles", type=int, default=500, help="timing: cycles per method")
    p.add_argument("--file", help="multi: trot.csv (thigh_deg, knee_deg at 50 Hz)")
    p.add_argument("--torque-limit", type=int, default=1000)
    p.add_argument("--accel", type=int, default=254)
    p.add_argument("--max-temp", type=int, default=60)
    p.add_argument("--min-volt", type=float, default=10.5)
    p.add_argument("--max-volt", type=float, default=12.8)
    p.add_argument("--label", default="run")
    p.add_argument("--out", default="sts_char_logs")
    a = p.parse_args()
    ids = [int(x) for x in a.ids.split(",")]
    if any(i not in ROLE for i in ids) or len(set(ids)) != len(ids):
        p.error("--ids: 1~12, 중복 없이")
    if a.mode == "multi":
        if not a.file:
            p.error("multi needs --file")
        try:
            load_trot(a.file)
        except (OSError, KeyError, ValueError) as e:
            p.error(f"--file: {e}")
    bus = Bus(a.port, a.baud, ids)
    try:
        (cmd_timing if a.mode == "timing" else cmd_multi)(bus, a)
    finally:
        bus.close()


if __name__ == "__main__":
    main()
