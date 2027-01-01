#!/usr/bin/env python3
"""BAEKGU two-bus STS3215 tool (front IDs 1-6, rear IDs 7-12). Read-only except where noted.

  setid    give a NEW id to the ONLY servo on a port (writes EEPROM, asks for "yes")
  check    ping both buses, report missing/unexpected IDs and one telemetry row per servo
  monitor  read all 12 at ~10 Hz with torque OFF; on any safety trip, torque OFF on both buses
  center   make the CURRENT shaft position read 2048 (180 deg) on the servos of one port, without
           turning the shaft (writes the servo's offset; asks for "yes"; re-reads to verify).
           Do it BEFORE horns are fitted. Persistence across power-off: verify on hardware.
  prepare  the check before every start: with torque OFF, set the acceleration (register 41) and the torque
           limit (48) on all 12, read them back together with 85, and say whether the robot may start.
           41 and 48 are RAM: a power cycle or a brownout resets them. --read-only writes nothing

No motion commands here (center writes an offset; the shaft does not turn): moving joints comes
later, after human approval of each test.
Needs: pip install feetech-servo-sdk   (module: scservo_sdk)

Examples
  python3 baekgu_bus.py setid --port /dev/ttyACM0 --new-id 1
  python3 baekgu_bus.py check --front /dev/ttyACM0 --rear /dev/ttyACM1
  python3 baekgu_bus.py monitor --front /dev/ttyACM0 --rear /dev/ttyACM1 --seconds 60
  python3 baekgu_bus.py center --port /dev/ttyACM0            # every BAEKGU id found on the port
  python3 baekgu_bus.py center --port /dev/ttyACM0 --ids 2    # one servo
  python3 baekgu_bus.py prepare --front /dev/ttyACM0 --rear /dev/ttyACM1 --read-only   # right after power-on
  python3 baekgu_bus.py prepare --front /dev/ttyACM0 --rear /dev/ttyACM1
"""
import argparse
import json
import os
import sys
import time

from joints import ALL, BUSES
from safety import Limits, SafetyMonitor

try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:  # keep --help usable without the SDK
    PortHandler = PacketHandler = None
    COMM_SUCCESS = 0

# STS3215 control table
ID_ADDR, LOCK = 5, 55                      # EEPROM id, EEPROM lock flag
TORQUE_ENABLE = 40
OFS = 31                                   # EEPROM position offset (2 bytes, sign bit 11)
ACCEL, MAX_ACCEL = 41, 85                  # acceleration (RAM), its ceiling (EEPROM, see max_accel.py)
GOAL_POS, TORQUE_LIMIT = 42, 48
CALIBRATE_HERE = 128                       # TORQUE_ENABLE value: "current position becomes 2048"
CENTER, CENTER_TOL = 2048, 3               # Feetech SMS_STS::CalibrationOfs() writes this (see center)
PRESENT_POS, PRESENT_LOAD = 56, 60
PRESENT_VOLT, PRESENT_TEMP, PRESENT_CURRENT = 62, 63, 69
STEPS_PER_DEG = 4096 / 360.0


def signed(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


class Bus:
    def __init__(self, port, baud=1_000_000):
        if PortHandler is None:
            sys.exit("scservo_sdk가 없어요: pip install feetech-servo-sdk")
        self.name = port
        self.port, self.ph = PortHandler(port), PacketHandler(0)
        if not self.port.openPort() or not self.port.setBaudRate(baud):
            sys.exit(f"포트를 열 수 없어요: {port} (경로, 권한, 보드레이트 확인)")

    def ping(self, i):
        try:
            _, res, _ = self.ph.ping(self.port, i)
        except (IndexError, TypeError, ValueError):
            return False
        return res == COMM_SUCCESS

    def scan(self, max_id=20):
        return [i for i in range(max_id + 1) if self.ping(i)]

    def r1(self, i, a):
        try:
            v, res, _ = self.ph.read1ByteTxRx(self.port, i, a)
        except (IndexError, TypeError, ValueError):
            return None
        return v if res == COMM_SUCCESS else None

    def r2(self, i, a):
        # SDK read*TxRx can raise IndexError when a reply reports success but carries no data
        # (2026-12-22, ID 6 right after the center write): treat it as a failed read.
        try:
            v, res, _ = self.ph.read2ByteTxRx(self.port, i, a)
        except (IndexError, TypeError, ValueError):
            return None
        return v if res == COMM_SUCCESS else None

    def r2_settled(self, i, a, tries=5):
        """Read after an EEPROM write: wait, clear the port, retry. On 2026-12-22 (ID 2) the
        first read right after writing address 85 failed and another register read wrong."""
        time.sleep(0.2)
        self.port.clearPort()
        for _ in range(tries):
            v = self.r2(i, a)
            if v is not None:
                return v
            time.sleep(0.05)
        return None

    def w1(self, i, a, v):
        return self.ph.write1ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def w2(self, i, a, v):
        return self.ph.write2ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def telemetry(self, i):
        pos, load = self.r2(i, PRESENT_POS), self.r2(i, PRESENT_LOAD)
        volt, temp, cur = self.r1(i, PRESENT_VOLT), self.r1(i, PRESENT_TEMP), self.r2(i, PRESENT_CURRENT)
        if None in (pos, load, volt, temp, cur):
            return None
        return dict(pos=pos, deg=pos / STEPS_PER_DEG, load_pct=signed(load, 10) / 10.0,
                    volt=volt / 10.0, temp=temp, current_a=signed(cur, 15) * 0.0065)

    def torque_off(self, ids):
        for i in ids:
            self.w1(i, TORQUE_ENABLE, 0)

    def close(self):
        self.port.closePort()


def row(i, joint, t):
    if t is None:
        return f"  ID {i:2d} {joint:12s} 응답 없음"
    return (f"  ID {i:2d} {joint:12s} {t['deg']:6.1f}°  load {t['load_pct']:6.1f}%  "
            f"{t['volt']:4.1f}V  {t['temp']:3d}°C  {t['current_a']:5.2f}A")


def cmd_setid(a):
    bus = Bus(a.port)
    try:
        found = bus.scan(a.max_id)
        if len(found) != 1:
            sys.exit(f"이 포트에 서보가 정확히 1개만 연결돼야 해요. 지금 응답: {found}")
        old = found[0]
        if not 1 <= a.new_id <= 12:
            sys.exit("BAEKGU ID는 1~12만 써요.")
        print(f"ID {old} → {a.new_id} 로 바꿔요 (서보 EEPROM 기록). 진행하려면 yes 입력:")
        if input().strip() != "yes":
            sys.exit("취소했어요.")
        bus.torque_off([old])
        ok = bus.w1(old, LOCK, 0) and bus.w1(old, ID_ADDR, a.new_id)
        time.sleep(0.2)                  # EEPROM write (see r2_settled)
        ok = ok and bus.w1(a.new_id, LOCK, 1)
        time.sleep(0.2)
        bus.port.clearPort()
        pinged = any(bus.ping(a.new_id) or time.sleep(0.05) for _ in range(5))
        print("완료" if ok and pinged else "실패: 전원과 배선을 확인하고 다시 해보세요.")
    finally:
        bus.close()


def cmd_center(a):
    """Feetech's own SMS_STS::CalibrationOfs(ID) is writeByte(ID, TORQUE_ENABLE, 128): the servo
    stores an offset so that its present position reads 2048. The shaft does not turn. Guards in
    case the servo briefly enables torque: torque limit 5 % and goal = present position before,
    goal = 2048 and torque OFF right after."""
    bus = Bus(a.port)
    ids = []
    try:
        found = [i for i in bus.scan(a.max_id) if 1 <= i <= 12]
        ids = [int(x) for x in a.ids.split(",")] if a.ids else found
        missing = [i for i in ids if i not in found]
        if not ids or missing:
            ids = [i for i in ids if i in found]
            sys.exit(f"응답하는 BAEKGU ID: {found}. 요청 {ids} 중 응답 없음: {missing or '-'}")
        print(f"{bus.name}: 가운데 맞출 서보 {ids}")
        before = {}
        for i in ids:
            pos, ofs = bus.r2(i, PRESENT_POS), bus.r2(i, OFS)
            if pos is None or ofs is None:
                sys.exit(f"ID {i}를 읽을 수 없어요.")
            before[i] = (pos, signed(ofs, 11))
            print(f"  ID {i:2d}  지금 {pos:4d} ({pos / STEPS_PER_DEG:5.1f}°)  offset {before[i][1]:+5d}")
        print(f"지금 축 위치를 {CENTER} (180°)로 정해요. 축은 돌지 않아요 (서보 EEPROM의 offset 기록).\n"
              "혼을 끼우지 않았고 손이 떨어져 있으면 yes 입력:")
        if input().strip() != "yes":
            sys.exit("취소했어요.")
        bad = []
        for i in ids:
            bus.torque_off([i])
            bus.w2(i, TORQUE_LIMIT, 50)
            bus.w2(i, GOAL_POS, before[i][0])
            ok = bus.w1(i, TORQUE_ENABLE, CALIBRATE_HERE)
            time.sleep(0.05)
            bus.w2(i, GOAL_POS, CENTER)
            bus.torque_off([i])
            ofs = bus.r2_settled(i, OFS)
            pos = bus.r2_settled(i, PRESENT_POS)
            # judge by the re-read, not the write reply: on 2026-12-22 (ID 2) the 128 write got no
            # reply although the offset was applied (347 -> 2048, offset +85 -> -1616)
            good = pos is not None and ofs is not None and abs(pos - CENTER) <= CENTER_TOL
            print(f"  ID {i:2d}  {before[i][0]:4d} → {pos if pos is not None else '----':>4}  "
                  f"offset {before[i][1]:+5d} → {signed(ofs, 11) if ofs is not None else '----':>5}  "
                  f"{'OK' if good else '실패'}{'' if ok else ' (128 쓰기 응답 없음)'}")
            if not good:
                bad.append(i)
    finally:
        bus.torque_off(ids)
        bus.close()
        print("토크 OFF")
    if bad:
        sys.exit(f"실패: {bad}. 전원과 배선을 확인하고 그 ID만 다시 하세요.")
    print(f"완료: {len(ids)}개 모두 {CENTER}±{CENTER_TOL}. 전원을 껐다 켠 뒤 check로 유지되는지 확인하세요.")


def start_problems(ids, regs, accel, torque_limit):
    """Pure check: regs = {id: dict(accel=, max_accel=, torque_limit=)} as READ from the servos (None = no answer).
    Returns one line per problem; the robot may start only when the list is empty. One slow servo is enough to
    refuse: with some servos at the factory acceleration the crawl falls in simulation (low-speed-gait README)."""
    out = []
    for i in ids:
        r = regs.get(i) or {}
        if r.get("max_accel") is None or r["max_accel"] < accel:
            out.append(f"ID {i}: 85(최대 가속) 읽음 {r.get('max_accel')}, {accel} 이상이어야 함")
        if r.get("accel") != accel:
            out.append(f"ID {i}: 41(가속) 읽음 {r.get('accel')}, 요청 {accel}")
        if r.get("torque_limit") != torque_limit:
            out.append(f"ID {i}: 48(토크 상한) 읽음 {r.get('torque_limit')}, 요청 {torque_limit}")
    return out


def read_config(bus, i):
    return dict(accel=bus.r1(i, ACCEL), max_accel=bus.r1(i, MAX_ACCEL), torque_limit=bus.r2(i, TORQUE_LIMIT))


def prepare_servos(buses, accel, torque_limit, write=True, tries=4):
    """buses: {Bus: [ids]}. Torque OFF, write 41 and 48, read back and rewrite up to `tries` times.
    Returns ({id: registers before}, {id: registers after}, problems). The walking loop calls this before torque ON
    and must not start with a non-empty problem list; it never moves a servo and never writes EEPROM."""
    before, after = {}, {}
    for bus, ids in buses.items():
        for i in ids:
            before[i] = after[i] = read_config(bus, i)
            if not write:
                continue
            bus.w1(i, TORQUE_ENABLE, 0)
            for k in range(1, tries + 1):
                bus.w2(i, TORQUE_LIMIT, torque_limit)
                bus.w1(i, ACCEL, accel)
                time.sleep(0.01)
                after[i] = dict(read_config(bus, i), writes=k)       # > 1: a write did not take the first time
                if not start_problems([i], after, accel, torque_limit):
                    break
    return before, after, start_problems([i for ids in buses.values() for i in ids], after, accel, torque_limit)


def cmd_prepare(a):
    buses = open_buses(a)
    ids = {bus: list(BUSES[name]) for name, bus in buses.items()}
    try:
        if not a.read_only:
            print(f"12개 토크 OFF, 41(가속) = {a.accel}, 48(토크 상한) = {a.torque_limit} 기록 (RAM). 축은 돌지 않아요.\n"
                  "로봇이 받침대에 있거나 누워 있으면 yes 입력 (토크가 꺼져 서 있던 로봇은 주저앉아요):")
            if input().strip() != "yes":
                sys.exit("취소했어요.")
        before, after, problems = prepare_servos(ids, a.accel, a.torque_limit, write=not a.read_only)
    finally:
        for bus in buses.values():
            bus.close()
    for i in sorted(after):
        b, r = before[i], after[i]
        print(f"  ID {i:2d} {ALL[i]:12s} 41: {b['accel']} → {r['accel']}   85: {r['max_accel']}   "
              f"48: {b['torque_limit']} → {r['torque_limit']}" + (f"   쓰기 {r['writes']}회" if "writes" in r else ""))
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, f"{time.strftime('%Y%m%d_%H%M%S')}_prepare.json")
    with open(path, "w") as f:
        json.dump(dict(read_only=a.read_only, accel=a.accel, torque_limit=a.torque_limit, before=before, after=after,
                       problems=problems), f, ensure_ascii=False, indent=1)
    print(f"저장: {path}")
    if problems:
        sys.exit("출발 금지:\n  " + "\n  ".join(problems))
    print("12개 설정 확인: 출발 가능 (설정만 확인, 관절 영점과 안전 점검은 별도)")


def open_buses(a):
    return {"front": Bus(a.front), "rear": Bus(a.rear)}


def cmd_check(a):
    buses = open_buses(a)
    try:
        for name, bus in buses.items():
            expected = BUSES[name]
            found = bus.scan(a.max_id)
            missing = sorted(set(expected) - set(found))
            extra = sorted(set(found) - set(expected))
            print(f"[{name}] {bus.name}: 응답 {found}  누락 {missing or '-'}  예상 밖 {extra or '-'}")
            for i, joint in expected.items():
                print(row(i, joint, bus.telemetry(i) if i in found else None))
    finally:
        for bus in buses.values():
            bus.close()


def cmd_monitor(a):
    buses = open_buses(a)
    ids = {name: list(BUSES[name]) for name in buses}
    mon = SafetyMonitor([i for v in ids.values() for i in v],
                        Limits(max_temp_c=a.max_temp, min_volt=a.min_volt))
    reason = None
    try:
        for name, bus in buses.items():
            bus.torque_off(ids[name])
        print("토크 OFF 상태로 12개를 읽어요. Ctrl+C로 종료.")
        t0 = time.time()
        while a.seconds <= 0 or time.time() - t0 < a.seconds:
            readings = {}
            for name, bus in buses.items():
                for i in ids[name]:
                    readings[i] = bus.telemetry(i)
            reason = mon.update(readings)
            print(f"--- {time.time() - t0:6.1f}s")
            for name in buses:
                for i in ids[name]:
                    print(row(i, BUSES[name][i], readings[i]))
            if reason:
                print(f"안전 정지: {reason}")
                break
            time.sleep(max(0.0, 0.1 - (time.time() - t0) % 0.1))
    except KeyboardInterrupt:
        print("\n중단했어요.")
    finally:
        for name, bus in buses.items():
            bus.torque_off(ids[name])
            bus.close()
        print("두 버스 모두 토크 OFF")
    if reason:
        sys.exit(1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["setid", "check", "monitor", "center", "prepare"])
    p.add_argument("--port", default="/dev/ttyACM0", help="setid: the port with ONE servo")
    p.add_argument("--new-id", type=int)
    p.add_argument("--ids", help="center: comma-separated ids (default: every BAEKGU id on --port)")
    p.add_argument("--front", default="/dev/ttyACM0")
    p.add_argument("--rear", default="/dev/ttyACM1")
    p.add_argument("--max-id", type=int, default=20)
    p.add_argument("--seconds", type=float, default=0)
    p.add_argument("--max-temp", type=int, default=60)
    p.add_argument("--min-volt", type=float, default=10.5)
    p.add_argument("--accel", type=int, default=254, help="prepare: register 41 (254 = fastest measured)")
    p.add_argument("--torque-limit", type=int, default=400,
                   help="prepare: register 48, 0-1000 (=0-100%%). 400 = the strength unit 1 was calculated for")
    p.add_argument("--read-only", action="store_true", help="prepare: only read and judge")
    p.add_argument("--out", default="sts_char_logs", help="prepare: folder of the log (not in Git)")
    a = p.parse_args()
    if not 1 <= a.accel <= 254 or not 0 < a.torque_limit <= 1000:
        p.error("--accel 1~254, --torque-limit 1~1000")
    if a.mode == "setid" and a.new_id is None:
        p.error("setid에는 --new-id 가 필요해요")
    {"setid": cmd_setid, "check": cmd_check, "monitor": cmd_monitor, "center": cmd_center,
     "prepare": cmd_prepare}[a.mode](a)


if __name__ == "__main__":
    main()
