"""baekgu_bus.py center with a fake servo SDK (no hardware): python3 test_center.py"""
import builtins
import sys
import types

# fake: present = (raw - ofs) mod 4096; TORQUE_ENABLE=128 stores ofs so present reads 2048
SERVOS = {}


def servo(raw):
    return dict(raw=raw, ofs=0, torque=0, goal=0, limit=1000, torque_on_goals=[])


def enc(v):
    return (-v & 0x7FF) | 0x800 if v < 0 else v


class PortHandler:
    def __init__(self, port): pass
    def openPort(self): return True
    def setBaudRate(self, b): return True
    def closePort(self): pass
    def clearPort(self): pass


class PacketHandler:
    def __init__(self, end): pass

    def ping(self, port, i):
        return 0, (0 if i in SERVOS else 1), 0

    def read2ByteTxRx(self, port, i, a):
        s = SERVOS.get(i)
        if s is None:
            return 0, 1, 0
        if a == 56:
            return (s["raw"] - s["ofs"]) % 4096, 0, 0
        if a == 31:
            return enc(s["ofs"]), 0, 0
        return 0, 0, 0

    def read1ByteTxRx(self, port, i, a):
        return 0, 0, 0

    def write1ByteTxRx(self, port, i, a, v):
        s = SERVOS[i]
        if a == 40:
            if v == 128:
                s["ofs"] = s["raw"] - 2048
                if s["ofs"] > 2047:
                    s["ofs"] -= 4096
                elif s["ofs"] < -2047:
                    s["ofs"] += 4096
                s["torque_on_goals"].append(s["goal"])   # worst case: torque comes on with this goal
            s["torque"] = 1 if v else 0
        return 0, 0

    def write2ByteTxRx(self, port, i, a, v):
        s = SERVOS[i]
        if a == 42:
            s["goal"] = v
        if a == 48:
            s["limit"] = v
        return 0, 0


sys.modules["scservo_sdk"] = types.SimpleNamespace(COMM_SUCCESS=0, PortHandler=PortHandler, PacketHandler=PacketHandler)
import baekgu_bus  # noqa: E402


def run(args, answer="yes"):
    builtins.input = lambda: answer
    sys.argv = ["baekgu_bus.py", "center", "--port", "/dev/fake"] + args
    try:
        baekgu_bus.main()
        return 0
    except SystemExit as e:
        return e.code


# 2026-12-22 check positions on the front bus (deg -> steps)
for i, deg in {1: 0.4, 2: 20.1, 3: 0.3, 4: 0.4, 5: 335.0, 6: 359.6}.items():
    SERVOS[i] = servo(int(round(deg * 4096 / 360)))
assert run([], answer="no") == "취소했어요."
assert all(s["ofs"] == 0 for s in SERVOS.values()), "nothing written when cancelled"
assert run(["--ids", "2"]) in (0, None)
assert SERVOS[2]["ofs"] != 0 and SERVOS[1]["ofs"] == 0, "only ID 2"
pre = {i: (s["raw"] - s["ofs"]) % 4096 for i, s in SERVOS.items()}
assert run([]) in (0, None)
for i, s in SERVOS.items():
    assert (s["raw"] - s["ofs"]) % 4096 == 2048, (i, s)
    assert s["torque"] == 0 and s["limit"] == 50, (i, s)
    # if torque came on at the 128 write, its goal was the pre-calibration present position (no jump)
    assert s["torque_on_goals"][-1] == pre[i], (i, s, pre[i])
assert run(["--ids", "9"]) != 0          # not on this port
SERVOS[3]["raw"] = SERVOS[3]["raw"]      # re-run is idempotent
assert run(["--ids", "3"]) in (0, None) and (SERVOS[3]["raw"] - SERVOS[3]["ofs"]) % 4096 == 2048
# 128 write applied but its reply lost (as on ID 2): still OK by re-read
_w = PacketHandler.write1ByteTxRx
def lost_reply(self, port, i, a, v):
    r = _w(self, port, i, a, v)
    return (1, 0) if (a == 40 and v == 128) else r
PacketHandler.write1ByteTxRx = lost_reply
SERVOS[4]["raw"] = 1000
SERVOS[4]["ofs"] = 0
assert run(["--ids", "4"]) in (0, None) and (SERVOS[4]["raw"] - SERVOS[4]["ofs"]) % 4096 == 2048
PacketHandler.write1ByteTxRx = _w
# SDK IndexError (empty success reply) on reads right after the write, as on ID 6
_r = PacketHandler.read2ByteTxRx
CALLS = {"n": 0}
def empty_reply(self, port, i, a):
    if i == 6 and SERVOS[6]["ofs"] != 0 and CALLS["n"] < 3:
        CALLS["n"] += 1
        raise IndexError("list index out of range")
    return _r(self, port, i, a)
PacketHandler.read2ByteTxRx = empty_reply
SERVOS[6]["ofs"] = 0
assert run(["--ids", "6"]) in (0, None), "retries must survive IndexError"
assert SERVOS[6]["torque"] == 0
PacketHandler.read2ByteTxRx = _r
print("center tests: OK")
