#!/usr/bin/env python3
"""Read or change one servo's acceleration ceiling (STS3215 address 85, Maximum_Acceleration).

Why (2026-12-22, ID 2, unloaded): step and speed runs accelerated at ~8.7-8.9 rad/s^2 whatever the
torque limit (50 % / 100 %) or --accel (0 / 254). Registers read back: 41 (Acceleration) = 50 even
after 254 was written, 85 = 50, 86 = 1. So 85 appears to cap 41. If the unit is 100 step/s^2
(Feetech STS manual for address 41; assumed, not confirmed, for 85), 50 = 5,000 step/s^2 = 7.7 rad/s^2.

Source for the address and how it is written: LeRobot v0.3.3 motors/feetech/tables.py
("Maximum_Acceleration": (85, 1), in the "Factory" block) and feetech.py configure_motors(), which
writes 85 = 254 and 41 = 254 on every connect with torque off and Lock (55) = 0, then Lock = 1.
LeRobot rewrites it on every connect, so whether 85 survives a power cycle is NOT known: check it.

  python3 max_accel.py read  --port P --id 2
  python3 max_accel.py write --port P --id 2 --value 100     # asks for "yes", re-reads
  python3 max_accel.py write --port P --id 2 --value 50      # back to the factory value
The shaft does not move: torque is turned off first and left off.
"""
import argparse
import sys
import time

try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError:
    PortHandler = PacketHandler = None
    COMM_SUCCESS = 0

TORQUE_ENABLE, ACCEL, LOCK, MAX_ACCEL, ACCEL_MULT = 40, 41, 55, 85, 86
FACTORY = 50          # value read on ID 2, 2026-12-22
MAX_VALUE = 254       # 1 byte; LeRobot uses 254 on STS3215 arms


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["read", "write"])
    p.add_argument("--port", required=True)
    p.add_argument("--id", type=int, required=True)
    p.add_argument("--value", type=int, help=f"write: 1-{MAX_VALUE} (factory {FACTORY})")
    p.add_argument("--baud", type=int, default=1_000_000)
    a = p.parse_args()
    if a.mode == "write" and (a.value is None or not 1 <= a.value <= MAX_VALUE):
        p.error(f"write에는 --value 1~{MAX_VALUE}가 필요해요 (공장값 {FACTORY})")
    if PortHandler is None:
        sys.exit("scservo_sdk가 없어요: pip install feetech-servo-sdk")
    port, ph = PortHandler(a.port), PacketHandler(0)
    if not port.openPort() or not port.setBaudRate(a.baud):
        sys.exit(f"포트를 열 수 없어요: {a.port}")

    def r1(addr, tries=5):
        """Read with retries: right after an EEPROM write (2026-12-22, ID 2) the first read of 85
        failed and 41 read 251, although the new value had taken effect."""
        for k in range(tries):
            try:
                v, res, _ = ph.read1ByteTxRx(port, a.id, addr)
            except (IndexError, TypeError, ValueError):   # empty "success" reply
                v, res = None, -1
            if res == COMM_SUCCESS:
                return v
            time.sleep(0.05)
        return None

    def w1(addr, v):
        return ph.write1ByteTxRx(port, a.id, addr, v)[0] == COMM_SUCCESS

    def show(tag):
        vals = {"41 가속도": r1(ACCEL), "85 최대 가속도": r1(MAX_ACCEL), "86 가속도 배수": r1(ACCEL_MULT), "55 잠금": r1(LOCK)}
        print(f"{tag}: " + "  ".join(f"{k} {v if v is not None else '읽기 실패'}" for k, v in vals.items()))
        return vals

    try:
        before = show(f"ID {a.id} 지금")
        if before["85 최대 가속도"] is None:
            sys.exit(f"ID {a.id}를 읽을 수 없어요.")
        if a.mode == "read":
            return
        print(f"주소 85를 {before['85 최대 가속도']} → {a.value}로 바꿔요. 토크는 끄고 시작하고 끈 채로 끝나요 "
              f"(축 안 돎). 되돌리려면 --value {FACTORY}. 진행하려면 yes 입력:")
        if input().strip() != "yes":
            sys.exit("취소했어요.")
        ok = w1(TORQUE_ENABLE, 0) and w1(LOCK, 0) and w1(MAX_ACCEL, a.value)
        w1(LOCK, 1)
        time.sleep(0.2)      # let the servo finish its EEPROM write before reading back
        port.clearPort()
        after = show(f"ID {a.id} 이후")
        if not ok or after["85 최대 가속도"] != a.value:
            sys.exit(f"실패: 85가 {after['85 최대 가속도']}로 읽혀요 (원하는 값 {a.value}).")
        print(f"완료. 전원을 껐다 켠 뒤 read로 85가 {a.value}인지 확인하세요 (유지 여부 미확인).")
    finally:
        w1(TORQUE_ENABLE, 0)
        port.closePort()


if __name__ == "__main__":
    main()
