"""max_accel.py with a fake SDK (no hardware): python3 test_max_accel.py"""
import builtins
import sys
import types

REG = {40: 0, 41: 50, 55: 1, 85: 50, 86: 1}
LOG = []


FAIL_NEXT = {"n": 0}


class PortHandler:
    def __init__(self, port): pass
    def clearPort(self): pass
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass


class PacketHandler:
    def __init__(self, end): pass

    def read1ByteTxRx(self, port, i, a):
        if FAIL_NEXT["n"]:
            FAIL_NEXT["n"] -= 1
            return 0, 1, 0
        return REG.get(a, 0), 0, 0

    def write1ByteTxRx(self, port, i, a, v):
        LOG.append((a, v))
        if a == 85 and REG[55] != 0:
            return 1, 0       # pretend a locked servo refuses (the tool must unlock first)
        REG[a] = v
        return 0, 0


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler)
import max_accel  # noqa: E402


def run(args, answer="yes"):
    builtins.input = lambda: answer
    sys.argv = ["max_accel.py"] + args + ["--port", "/dev/fake", "--id", "2"]
    try:
        max_accel.main()
        return 0
    except SystemExit as e:
        return e.code


assert run(["read"]) in (0, None) and not [w for w in LOG if w[0] != 40], "read writes nothing but torque off"
assert run(["write", "--value", "100"], answer="no") == "취소했어요." and REG[85] == 50
assert run(["write", "--value", "100"]) in (0, None) and REG[85] == 100 and REG[55] == 1 and REG[40] == 0
order = [a for a, _ in LOG]
assert order.index(55) < order.index(85), "unlock before writing 85"
assert run(["write", "--value", "50"]) in (0, None) and REG[85] == 50
import max_accel as m  # noqa: E402
_w = PacketHandler.write1ByteTxRx
def busy_after_lock(self, port, i, a, v):   # first 2 reads after the final lock fail, like ID 2
    r = _w(self, port, i, a, v)
    if a == 55 and v == 1:
        FAIL_NEXT["n"] = 2
    return r
PacketHandler.write1ByteTxRx = busy_after_lock
assert run(["write", "--value", "100"]) in (0, None) and REG[85] == 100, "retry must recover"
PacketHandler.write1ByteTxRx = _w
assert run(["write", "--value", "0"]) != 0 and run(["write", "--value", "300"]) != 0 and run(["write"]) != 0
print("max_accel tests: OK")
