"""Tests of stiffness.py with a simulated servo whose stiffness is known (no hardware): python3 test_stiffness.py

The fake runs on its own clock: delay, acceleration-limited target, PD, dry friction, a weight on the arm, 12-bit encoder.
It is the model the analysis assumes, so this checks the method and the arithmetic, not whether a real C018 behaves like that."""
import builtins
import math
import os
import random
import sys
import tempfile
import types

import numpy as np

CLOCK = [0.0]
FAKE = types.SimpleNamespace(time=lambda: CLOCK[0], sleep=lambda s: CLOCK.__setitem__(0, CLOCK[0] + s), strftime=lambda f: "fake")


class PortHandler:
    def __init__(self, port): pass
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass


class PacketHandler:
    """One servo; class attributes describe it."""
    kp, kv, J, friction, up, arm, grams, load_per_nm = 350.0, 1.0, 0.018, 0.03, 1, 0.1, 0.0, 34.0
    accel, delay = 47.0, 0.04
    regs, dead, dropped, volt = {}, False, 0, 120

    def __init__(self, end):
        self.q = self.w = self.sp = self.v = self.tau = 0.0       # rad from count 2048
        self.t, self.goals = CLOCK[0], [(-1.0, 0.0)]
        PacketHandler.last = self

    def run(self):
        dt = 0.00025
        while self.t < CLOCK[0]:
            self.t += dt
            if not self.regs.get(40):
                continue
            while len(self.goals) > 1 and self.goals[1][0] <= self.t - self.delay:
                self.goals.pop(0)
            g, dv = self.goals[0][1], self.accel * dt
            e = g - self.sp
            want = math.copysign(min(math.sqrt((0.5 * dv) ** 2 + 2 * self.accel * abs(e)) - 0.5 * dv, 5.0), e)
            new = self.v + max(-dv, min(dv, want - self.v))
            if (g - self.sp - new * dt) * e <= 0 and abs(self.v) <= dv:
                self.sp, self.v = g, 0.0
            else:
                self.sp, self.v = self.sp + new * dt, new
            m = self.grams / 1000
            J = self.J + m * self.arm ** 2
            self.tau = max(-2.94, min(2.94, self.kp * (self.sp - self.q) - self.kv * self.w))
            self.w += (self.tau - self.up * m * 9.81 * self.arm * math.cos(self.q)) / J * dt
            rub = self.friction / J * dt
            self.w = 0.0 if abs(self.w) <= rub else self.w - math.copysign(rub, self.w)
            self.q += self.w * dt

    def write1ByteTxRx(self, port, i, a, v):
        self.regs[a] = v
        return 0, 0

    def read1ByteTxRx(self, port, i, a):
        return self.regs.get(a, 0), 0, 0

    def write2ByteTxRx(self, port, i, a, v):
        if a == 42:
            self.run()
            self.goals.append((self.t, (v - 2048) * 2 * math.pi / 4096))
        return 0, 0

    def readTxRx(self, port, i, addr, n):
        CLOCK[0] += random.uniform(0.0008, 0.0014)
        self.run()
        if self.dead:
            return [], 1, 0
        d = [0] * n
        pos, load = int(round(2048 + self.q * 4096 / (2 * math.pi))), round(self.tau * self.load_per_nm * 10)
        load = min(abs(load), 1000) | (1024 if load < 0 else 0)
        d[0], d[1], d[4], d[5], d[6], d[7] = pos & 255, pos >> 8, load & 255, load >> 8, self.volt, 30
        return d, 0, 0


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler)
import stiffness  # noqa: E402
import sts_char  # noqa: E402

stiffness.time = sts_char.time = FAKE
TMP = tempfile.mkdtemp()


def ask(rec, goal, text):
    """Stands in for the person: hangs the weight, then presses Enter two seconds later."""
    PacketHandler.grams = 0.0 if "추를 떼고" in text else rec.grams
    rec.run_until(CLOCK[0] + 2, goal)
    return not rec.stop_reason


stiffness.hold_until_enter = ask


def run(*args, answer="yes", **servo):
    PacketHandler.regs, PacketHandler.grams = {}, 0.0
    for k, v in servo.items():
        setattr(PacketHandler, k, v)
    builtins.input = lambda: answer
    sys.argv = ["stiffness.py", "measure", "--id", "2", "--arm-mm", "100", "--out", TMP, *args]
    got = []
    keep, stiffness.analyze = stiffness.analyze, lambda path: got.append(path)
    try:
        stiffness.main()
    except SystemExit as e:
        return e.code, got
    finally:
        stiffness.analyze = keep
    return 0, got


# the stiffness comes back, soft or stiff, whichever way the arm points, with a wrong level and an arm that weighs something
random.seed(1)
for kp, J, kv, up in ((25, 0.0013, 0.12, 1), (176, 0.009, 1.0, -1), (352, 0.018, 2.0, 1)):
    code, (path,) = run("--up", str(up), kp=float(kp), J=J, kv=kv, up=up)
    assert code == 0 and PacketHandler.last.regs[40] == 0, "torque must be off after a run"
    r = stiffness.stiffness(stiffness.sags(*stiffness.read(path)))
    print(f"true kp {kp}: found {r['kp']:.0f} ({r['low']:.0f}..{r['high']:.0f}), friction {r['friction']:.3f}, load {r['load']:.1f} %/N.m")
    assert r["low"] * 0.97 < kp < r["high"] * 1.03 and abs(r["kp"] / kp - 1) < 0.35, r      # stiff = few counts of sag = wide range
    assert kp > 100 or r["high"] < 30, r
    assert kp < 300 or r["low"] > 150, r                                    # must never be taken for the 25 of the simulations
    assert abs(r["load"] - 34) < 2, r
    assert -0.03 < r["friction"] < 0.08, r                                  # 0.03 is true; less than a count of sag, so only roughly

# refused before anything moves
assert "정격" in run("--up", "1", "--grams", "0,500,1500")[0]
assert "3가지" in run("--up", "1", "--grams", "0,500")[0]
assert run("--up", "1", answer="no")[0] == "취소했어요." and PacketHandler.last.regs.get(40, 0) == 0

# safety stops: torque off, no analysis of half a run
code, got = run("--up", "1", volt=100)
assert "전압" in code and PacketHandler.last.regs[40] == 0 and not got
PacketHandler.volt = 120
real = stiffness.one_weight


def cable_out(servo, rec, level, up):
    PacketHandler.dead = rec.grams == 200
    real(servo, rec, level, up)


stiffness.one_weight = cable_out
code, got = run("--up", "1")
assert "통신" in code and PacketHandler.last.regs[40] == 0 and not got
PacketHandler.dead, stiffness.one_weight = False, real
code, got = run("--up", "1", kp=3.0, J=0.0013, kv=0.05)                 # far too soft: sags out of the allowed angle
assert "허용 범위" in code and PacketHandler.last.regs[40] == 0 and not got

assert not np.isnan(stiffness.torque(500, 100)) and abs(stiffness.torque(500, 100) - 0.4905) < 1e-4
print("STIFFNESS_TEST_OK", len(os.listdir(TMP)) // 2, "runs")
