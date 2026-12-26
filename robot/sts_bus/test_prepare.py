"""baekgu_bus.py prepare with a fake servo SDK (no hardware): python3 test_prepare.py"""
import builtins
import glob
import json
import os
import sys
import tempfile
import types

REG = {}            # id -> {address: value}
LOSE = {}           # id -> how many writes to 41 are still lost
WRITES = []


class PortHandler:
    def __init__(self, port): self.ids = range(1, 7) if "front" in port else range(7, 13)
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass
    def clearPort(self): pass


class PacketHandler:
    def __init__(self, end): pass

    def _read(self, port, i, a):
        return (REG[i][a], 0, 0) if i in port.ids and i in REG else (0, 1, 0)

    read1ByteTxRx = read2ByteTxRx = _read

    def _write(self, port, i, a, v):
        if i not in port.ids or i not in REG:
            return 1, 0
        WRITES.append((i, a, v))
        if a == 41 and LOSE.get(i, 0) > 0:
            LOSE[i] -= 1                       # reported as sent, never applied (2026-12-23)
        else:
            REG[i][a] = min(v, REG[i][85]) if a == 41 else v     # 85 caps 41 (2026-12-22)
        return 0, 0

    write1ByteTxRx = write2ByteTxRx = _write


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler)
import baekgu_bus  # noqa: E402

OUT = tempfile.mkdtemp()


def reset():
    REG.clear(), LOSE.clear(), WRITES.clear()
    REG.update({i: {40: 1, 41: 0, 48: 1000, 85: 254} for i in range(1, 13)})      # as after power-on


def run(*args, answer="yes"):
    builtins.input = lambda: answer
    sys.argv = ["baekgu_bus.py", "prepare", "--front", "front", "--rear", "rear", "--out", OUT, *args]
    try:
        baekgu_bus.main()
        return None
    except SystemExit as e:
        return e.code


reset()
assert run(answer="no") == "취소했어요." and not WRITES
msg = run("--read-only")                       # after power-on 41 = 0: not ready, and nothing was written
assert "출발 금지" in msg and msg.count("41(가속)") == 12 and not WRITES, msg
assert run("--torque-limit", "400") is None
assert all(r == {40: 0, 41: 254, 48: 400, 85: 254} for r in REG.values()), REG
assert {a for _, a, _ in WRITES} == {40, 41, 48}, "RAM only: no EEPROM address, no goal position"
assert all(v == 0 for _, a, v in WRITES if a == 40), "never turns torque on"
log = json.load(open(sorted(glob.glob(OUT + "/*_prepare.json"))[-1]))
assert log["before"]["5"]["accel"] == 0 and log["after"]["5"]["accel"] == 254 and log["problems"] == []

reset()
LOSE[8] = 2                                    # lost twice: rewritten
assert run() is None and REG[8][41] == 254
log = json.load(open(max(glob.glob(OUT + "/*_prepare.json"), key=os.path.getmtime)))
assert log["after"]["8"]["writes"] == 3 and log["after"]["7"]["writes"] == 1, log["after"]
reset()
LOSE[8] = 99                                   # never takes: refused, and only that servo is named
msg = run()
assert "출발 금지" in msg and "ID 8: 41" in msg and "ID 7" not in msg, msg
reset()
REG[3][85] = 50                                # ceiling still at the factory value
msg = run()
assert "ID 3: 85" in msg and "ID 3: 41(가속) 읽음 50" in msg, msg
reset()
del REG[12]                                    # no answer
assert "ID 12: 41(가속) 읽음 None" in run()
assert baekgu_bus.start_problems([1], {}, 254, 1000) and not baekgu_bus.start_problems(
    [1], {1: dict(accel=254, max_accel=254, torque_limit=1000)}, 254, 1000)
print("prepare tests: OK")
