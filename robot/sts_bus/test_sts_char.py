"""Unit tests for sts_char.py with a fake servo SDK (no hardware): python3 test_sts_char.py"""
import builtins
import math
import sys
import time
import types

# ---- fake scservo_sdk: one servo with first-order position dynamics and a speed cap
STATE = dict(pos=2048.0, goal=2048, torque=0, temp=25.0, t=None, fail=0, reads=0, fail_after=None)
VMAX_STEPS = 4.71 / (2 * math.pi / 4096)


class PortHandler:
    def __init__(self, port): pass
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass


class PacketHandler:
    def __init__(self, end): pass

    def _advance(self):
        now = time.time()
        dt = 0.0 if STATE["t"] is None else now - STATE["t"]
        STATE["t"] = now
        if STATE["torque"]:
            err = STATE["goal"] - STATE["pos"]
            step = max(-VMAX_STEPS * dt, min(VMAX_STEPS * dt, err * min(1.0, 40 * dt)))
            STATE["pos"] += step
            STATE["temp"] += 0.5 * dt

    def write1ByteTxRx(self, port, i, a, v):
        if a == 40:
            STATE["torque"] = v
        STATE.setdefault("regs", {})[a] = v
        return 0, 0

    def read1ByteTxRx(self, port, i, a):
        return STATE.get("regs", {}).get(a, 0), 0, 0

    def write2ByteTxRx(self, port, i, a, v):
        if a == 42:
            STATE["goal"] = v
        return 0, 0

    def readTxRx(self, port, i, addr, n):
        time.sleep(0.002)
        self._advance()
        STATE["reads"] += 1
        if STATE["fail_after"] is not None and STATE["reads"] >= STATE["fail_after"]:
            STATE["fail_after"], STATE["fail"] = None, 5
        if STATE["fail"]:
            STATE["fail"] -= 1
            return [], 1, 0
        d = [0] * n
        pos = int(round(STATE["pos"])) % 4096
        d[0], d[1] = pos & 255, pos >> 8
        d[62 - 56] = 120
        d[63 - 56] = int(STATE["temp"])
        cur = 100 if STATE["torque"] else 0
        d[69 - 56], d[70 - 56] = cur & 255, cur >> 8
        return d, 0, 0


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler)
import sts_char  # noqa: E402

# ---- pure analysis
assert sts_char.unwrap_steps([4090, 5, 10]) == [4090, 4101, 4106]
t = [k * 0.01 for k in range(101)]
pos = [2048 + int(round(k * 0.01 * 4.0 / (2 * math.pi / 4096))) for k in range(101)]  # 4 rad/s ramp
sp = sts_char.analyze_speed([dict(t=a, pos=b, current_a=0.1) for a, b in zip(t, pos)])
assert abs(sp["vel_peak_rad_s"] - 4.0) < 0.1 and abs(sp["vel_p95_rad_s"] - 4.0) < 0.1, sp
rows = [dict(t=k * 0.01, goal=2048 if k < 10 else 2148, pos=2048 if k < 13 else min(2148, 2048 + (k - 12) * 20)) for k in range(60)]
st = sts_char.analyze_steps(rows)
assert len(st) == 1 and st[0]["first_move_s"] == 0.03 and st[0]["delay_10_s"] == 0.03 and st[0]["final_error_steps"] == 0, st
h = sts_char.analyze_hold([dict(t=k, temp=25 + k, load_pct=30.0, current_a=0.5, pos=2048) for k in range(40)])
assert h["time_to_plus10c_s"] == 10 and h["time_to_60c_s"] == 35 and h["load_pct_last5s"] == 30.0, h
# 2 kHz rows at 35 C with bad 1-3 sample readings (as logged 2026-12-22): sustained max stays 35
spiky = [dict(t=k / 2000, temp=35, load_pct=0.0, current_a=0.0, pos=2048) for k in range(4000)]
for k, v in [(1000, 57), (1001, 57), (1015, 50), (2500, 80), (3000, 150), (3001, 150), (3002, 150)]:
    spiky[k]["temp"] = v
h = sts_char.analyze_hold(spiky)
assert h["temp_max_c"] == 35 and h["temp_raw_max_c"] == 150 and h["time_to_60c_s"] is None, h


# ---- end-to-end with the fake servo
def run(args, answer="yes"):
    builtins.input = lambda: answer
    sys.argv = ["sts_char.py"] + args + ["--out", "/tmp/sts_char_test"]
    try:
        sts_char.main()
        return 0
    except SystemExit as e:
        return e.code


assert run(["speed", "--id", "3", "--degrees", "60", "--cycles", "1", "--dwell", "0.6"]) in (0, None)
assert STATE["torque"] == 0, "torque must be off after a run"
assert run(["step", "--id", "3", "--degrees", "10", "--cycles", "1", "--dwell", "0.3"]) in (0, None)
assert run(["speed", "--id", "3"], answer="no") == "취소했어요."
assert STATE["torque"] == 0
STATE.update(reads=0, fail_after=50)
assert run(["hold", "--id", "3", "--seconds", "2"]) == 1  # comm loss stops the run
assert STATE["torque"] == 0
STATE["fail"] = 0

# ---- track: plays a file, follows the time base, stops sending after a safety stop, refuses unsafe files
import csv  # noqa: E402
import glob  # noqa: E402
import os  # noqa: E402
import tempfile  # noqa: E402

TMP = tempfile.mkdtemp()


def target_file(deg, dt=0.02, name="t.csv"):
    path = os.path.join(TMP, name)
    with open(path, "w") as f:
        f.write("t_s,thigh_deg\n" + "".join(f"{k * dt:.3f},{x}\n" for k, x in enumerate(deg)))
    return path


wave = [10 * math.sin(2 * math.pi * k / 50) for k in range(51)]     # 1 s, +-10 deg
STATE.update(pos=2048.0, goal=2048, temp=25.0, reads=0)
assert run(["track", "--id", "2", "--file", target_file(wave), "--label", "wave"]) in (0, None)
assert STATE["torque"] == 0 and STATE["goal"] == 2048
rows = list(csv.DictReader(open(sorted(glob.glob("/tmp/sts_char_test/*_track_id2_wave.csv"))[-1])))
goals = [int(r["goal"]) for r in rows]
assert max(goals) == 2048 + round(10 * 4096 / 360) and min(goals) == 2048 - round(10 * 4096 / 360), (min(goals), max(goals))
moving = [float(r["t"]) for r in rows if int(r["goal"]) != 2048]
assert 0.9 < moving[-1] - moving[0] < 1.05, moving[-1] - moving[0]                          # played in real time
for bad in ([0, 20, 0], [0, 3] + [6] * 5, [5] * 5, [0, float("nan"), 0], [k * 7.0 for k in range(8)] + [k * 7.0 for k in range(7, -1, -1)]):
    assert "목표 파일" in str(run(["track", "--id", "2", "--file", target_file(bad)])), bad
assert "목표 파일" in str(run(["track", "--id", "2", "--file", target_file(wave), "--column", "nope"]))
assert "목표 파일" in str(run(["track", "--id", "2", "--file", target_file(wave, dt=0.5)]))
assert "--file" in str(run(["track", "--id", "2"]))
assert run(["track", "--id", "2", "--file", target_file(wave)], answer="no") == "취소했어요."
assert STATE["torque"] == 0
SENT = []
_orig_write = PacketHandler.write2ByteTxRx
PacketHandler.write2ByteTxRx = lambda self, port, i, a, v: (SENT.append(v) if a == 42 else None, _orig_write(self, port, i, a, v))[1]
STATE.update(pos=2048.0, reads=0, fail_after=350)
assert run(["track", "--id", "2", "--file", target_file(wave)]) == 1                        # comm loss mid-way
assert STATE["torque"] == 0 and 2 < len(SENT) < 45, len(SENT)
PacketHandler.write2ByteTxRx = _orig_write
STATE.update(fail=0, fail_after=None, pos=2048.0)
real = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../experiments/low-speed-gait/bench_target_crawl.csv")
for col in ("thigh_deg", "knee_servo_deg"):
    assert len(sts_char.load_targets(real, col)[0]) == 361
SPIKE = {"n": 0}
_orig_read = PacketHandler.readTxRx
def spiky_read(self, port, i, a, n):
    data, res, err = _orig_read(self, port, i, a, n)
    SPIKE["n"] += 1
    if data and SPIKE["n"] in (40, 41, 200):
        data = list(data); data[63 - 56] = 150
    return data, res, err
PacketHandler.readTxRx = spiky_read
STATE.update(temp=25.0)
assert run(["step", "--id", "3", "--degrees", "10", "--cycles", "1", "--dwell", "0.3"]) in (0, None), "single spike stopped the run"
PacketHandler.readTxRx = _orig_read
STATE.update(temp=59.8)
code = run(["hold", "--id", "3", "--seconds", "2"])
assert code == 1 and STATE["torque"] == 0, code
STATE.update(temp=25.0, pos=2048.0)

# ---- register 41: a lost write is retried, one that never takes refuses to start (torque stays off)
import json  # noqa: E402

_w1 = PacketHandler.write1ByteTxRx
LOST = {"n": 0}


def lossy_write(self, port, i, a, v):
    if a == 41 and LOST["n"] > 0:
        LOST["n"] -= 1
        return 0, 0                      # reported as sent, never applied
    if a == 40 and v == 1:
        STATE["torque_on"] = STATE.get("torque_on", 0) + 1
    return _w1(self, port, i, a, v)


PacketHandler.write1ByteTxRx = lossy_write
STATE["regs"] = {41: 50, 85: 254}
LOST["n"], STATE["torque_on"] = 2, 0
assert run(["step", "--id", "3", "--cycles", "1", "--dwell", "0.1", "--accel", "254", "--label", "lossy"]) in (0, None)
assert STATE["regs"][41] == 254 and STATE["torque_on"] == 1
log = json.load(open(sorted(glob.glob("/tmp/sts_char_test/*_step_id3_lossy.json"))[-1]))
assert (log["accel"], log["reg41_read"], log["reg85_read"]) == (254, 254, 254), log
STATE["regs"], STATE["torque_on"] = {41: 50, 85: 50}, 0
LOST["n"] = 99
msg = str(run(["step", "--id", "3", "--cycles", "1", "--dwell", "0.1", "--accel", "254"]))
assert "시작하지 않아요" in msg and STATE["torque_on"] == 0 and STATE["torque"] == 0, msg
LOST["n"] = 0
PacketHandler.write1ByteTxRx = _w1

# ---- sustained load stops (1.5 s), a short peak does not
_rd = PacketHandler.readTxRx
LOAD = {"until": 0.0}


def loaded_read(self, port, i, a, n):
    data, res, err = _rd(self, port, i, a, n)
    if data and time.time() < LOAD["until"]:
        data = list(data)
        data[60 - 56], data[61 - 56] = 900 & 255, 900 >> 8      # 90 %
    return data, res, err


PacketHandler.readTxRx = loaded_read
LOAD["until"] = time.time() + 1.0
assert run(["hold", "--id", "3", "--seconds", "1.8"]) in (0, None)
LOAD["until"] = time.time() + 60
t0 = time.time()
assert run(["hold", "--id", "3", "--seconds", "5"]) == 1 and STATE["torque"] == 0
assert 1.4 < time.time() - t0 < 2.2, time.time() - t0
PacketHandler.readTxRx = _rd
print("sts_char tests: OK")
