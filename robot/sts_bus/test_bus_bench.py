"""Unit tests for bus_bench.py with a fake servo SDK (no hardware): python3 test_bus_bench.py"""
import builtins
import os
import sys
import tempfile
import types
from pathlib import Path

S = {}  # id -> dict(pos, goal, torque, accel)


def reset(volt=122):
    S.clear()
    for i in range(1, 13):
        S[i] = dict(pos=2048.0, goal=2048, torque=0, regs={}, volt=volt)


class PortHandler:
    def __init__(self, p): pass
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass


class PacketHandler:
    def __init__(self, end): pass
    def write1ByteTxRx(self, port, i, a, v):
        S[i]["regs"][a] = v
        if a == 40:
            S[i]["torque"] = v
        return 0, 0
    def write2ByteTxRx(self, port, i, a, v):
        if a == 42:
            S[i]["goal"] = v
        return 0, 0
    def read1ByteTxRx(self, port, i, a):
        return S[i]["regs"].get(a, 0), 0, 0
    def readTxRx(self, port, i, a, n):
        return block(i), 0, 0


def block(i):
    s = S[i]
    if s["torque"]:
        s["pos"] += 0.6 * (s["goal"] - s["pos"])
    d = [0] * 15
    p = int(round(s["pos"])) % 4096
    d[0], d[1] = p & 255, p >> 8
    d[4], d[5] = 200 & 255, (200 | 1 << 10) >> 8          # load -20.0 %
    d[6], d[7] = s["volt"], 30
    d[13], d[14] = 50, 0
    return d


class GroupSyncRead:
    """Same behaviour as feetech-servo-sdk 1.0.0: stops at the first silent servo, old data of the rest stays."""
    def __init__(self, port, ph, start, n): self.data_dict = {}
    def clearParam(self): self.data_dict.clear()
    def addParam(self, i): self.data_dict[i] = []
    def txRxPacket(self):
        for i in self.data_dict:
            self.data_dict[i] = [] if S[i].get("silent") else block(i)
            if not self.data_dict[i]:
                return 1
        return 0
    def isAvailable(self, i, a, n): return len(self.data_dict.get(i, [])) >= n
    def getData(self, i, a, n):
        d = self.data_dict[i]
        o = a - 56
        return d[o] if n == 1 else d[o] | (d[o + 1] << 8)


class GroupSyncWrite:
    def __init__(self, port, ph, start, n): self.p = {}
    def clearParam(self): self.p = {}
    def addParam(self, i, data): self.p[i] = data
    def txPacket(self):
        for i, d in self.p.items():
            S[i]["goal"] = d[0] | (d[1] << 8)
        return 0


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler,
                                                  GroupSyncRead=GroupSyncRead, GroupSyncWrite=GroupSyncWrite)
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bus_bench  # noqa: E402

TROT = Path(__file__).resolve().parents[2] / "experiments/servo-arrival/sysid/trot.csv"


def run(args, answer="yes"):
    builtins.input = lambda *a: answer
    sys.argv = ["bus_bench.py"] + args
    try:
        bus_bench.main()
        return 0
    except SystemExit as e:
        return e.code


out = tempfile.mkdtemp()
# targets
n, seq = bus_bench.load_trot(str(TROT))
assert n == 251 + 12
assert bus_bench.target_deg(seq, 1, 50) == 0.0                       # shoulder holds
assert bus_bench.target_deg(seq, 2, 50) != bus_bench.target_deg(seq, 5, 50)   # lf vs rf phase differs
assert bus_bench.target_deg(seq, 5, 12) == 0.0                        # late leg still at 0 during its delay
# timing: no torque, no motion
reset()
assert run(["timing", "--port", "x", "--ids", "1,2,3,4,5,6", "--cycles", "20"]) in (0, None)
assert all(S[i]["torque"] == 0 and abs(S[i]["pos"] - 2048) < 1 for i in range(1, 7))
# multi: runs, ends with torque off, writes CSV, accel register set
reset()
assert run(["multi", "--port", "x", "--ids", "1,2,3,4,5,6", "--file", str(TROT), "--out", out]) in (0, None)
assert all(S[i]["torque"] == 0 and S[i]["regs"][41] == 254 for i in range(1, 7))
assert any(f.endswith(".csv") for f in os.listdir(out))
# cancel: nothing written, torque never on
reset()
assert run(["multi", "--port", "x", "--ids", "7,8,9", "--file", str(TROT), "--out", out], answer="no") not in (0, None)
assert all(S[i]["torque"] == 0 and 41 not in S[i]["regs"] for i in (7, 8, 9))
# over-voltage: safety stop, torque off
reset(volt=130)
assert run(["multi", "--port", "x", "--ids", "1,2", "--file", str(TROT), "--out", out]) == 1
assert S[1]["torque"] == 0 and S[2]["torque"] == 0
# a silent servo: the ones after it must not come back with old values
reset()
bus = bus_bench.Bus("x", 1_000_000, [1, 2, 3, 4])
assert set(bus.sync_read()) == {1, 2, 3, 4} and bus.sync_read()[1]["load_pct"] == -20.0
S[2]["silent"] = True
assert set(bus.sync_read()) == {1}
# bad ids
assert run(["timing", "--port", "x", "--ids", "1,1"]) not in (0, None)
print("bus_bench tests: OK")
