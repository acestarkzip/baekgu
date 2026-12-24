#!/usr/bin/env python3
"""BAEKGU STS3215 bench test (one servo, nothing attached to the horn).

  scan     find servos on the bus (read-only)
  monitor  print position/voltage/temp/current/load (read-only, torque stays off)
  move     small, slow, low-torque back-and-forth around the current position

Needs: pip install feetech-servo-sdk   (module: scservo_sdk)
Safety: torque is always turned off on exit or Ctrl+C.
"""
import argparse, sys, time
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# STS3215 control table (RAM)
TORQUE_ENABLE, ACCEL, GOAL_POS, GOAL_SPEED, TORQUE_LIMIT = 40, 41, 42, 46, 48
PRESENT_POS, PRESENT_SPEED, PRESENT_LOAD = 56, 58, 60
PRESENT_VOLT, PRESENT_TEMP, PRESENT_CURRENT = 62, 63, 69
STEPS_PER_DEG = 4096 / 360.0

def signed(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v

class Bus:
    def __init__(self, port, baud):
        self.port = PortHandler(port)
        self.ph = PacketHandler(0)  # STS series = protocol end 0
        if not self.port.openPort():
            sys.exit(f"포트를 열 수 없어요: {port} (권한 또는 경로 확인)")
        if not self.port.setBaudRate(baud):
            sys.exit(f"보드레이트 설정 실패: {baud}")

    def r1(self, i, a):
        try:
            v, res, err = self.ph.read1ByteTxRx(self.port, i, a)
        except (IndexError, TypeError, ValueError):  # empty "success" reply (seen 2026-12-22)
            return None
        return v if res == COMM_SUCCESS else None

    def r2(self, i, a):
        try:
            v, res, err = self.ph.read2ByteTxRx(self.port, i, a)
        except (IndexError, TypeError, ValueError):  # empty "success" reply (seen 2026-12-22)
            return None
        return v if res == COMM_SUCCESS else None

    def w1(self, i, a, v):
        return self.ph.write1ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def w2(self, i, a, v):
        return self.ph.write2ByteTxRx(self.port, i, a, v)[0] == COMM_SUCCESS

    def telemetry(self, i):
        pos, spd, load = self.r2(i, PRESENT_POS), self.r2(i, PRESENT_SPEED), self.r2(i, PRESENT_LOAD)
        volt, temp, cur = self.r1(i, PRESENT_VOLT), self.r1(i, PRESENT_TEMP), self.r2(i, PRESENT_CURRENT)
        if None in (pos, spd, load, volt, temp, cur):
            return None
        return dict(pos=pos, deg=pos / STEPS_PER_DEG, speed=signed(spd, 15),
                    load_pct=signed(load, 10) / 10.0, volt=volt / 10.0, temp=temp,
                    current_a=signed(cur, 15) * 0.0065)

def fmt(t):
    return (f"pos {t['pos']:4d} ({t['deg']:6.1f}°)  speed {t['speed']:5d}  load {t['load_pct']:6.1f}%  "
            f"{t['volt']:4.1f}V  {t['temp']:3d}°C  {t['current_a']:5.2f}A")

def cmd_scan(bus, a):
    found = []
    for i in range(0, a.max_id + 1):
        try:
            model, res, err = bus.ph.ping(bus.port, i)
        except (IndexError, TypeError, ValueError):
            continue
        if res == COMM_SUCCESS:
            found.append(i)
            print(f"ID {i}: 응답함 (model {model})")
    if not found:
        print("응답하는 서보가 없어요. 전원, 배선, 포트, 보드레이트를 확인하세요.")

def cmd_monitor(bus, a):
    bus.w1(a.id, TORQUE_ENABLE, 0)
    print("토크 OFF 상태로 읽기만 해요. 손으로 혼을 천천히 돌려 보세요. Ctrl+C로 종료.")
    t0 = time.time()
    while a.seconds <= 0 or time.time() - t0 < a.seconds:
        t = bus.telemetry(a.id)
        print(fmt(t) if t else "읽기 실패")
        time.sleep(0.2)

def cmd_move(bus, a):
    t = bus.telemetry(a.id)
    if not t:
        sys.exit("서보를 읽을 수 없어요.")
    center = t["pos"]
    delta = int(a.degrees * STEPS_PER_DEG)
    lo, hi = max(0, center - delta), min(4095, center + delta)
    print(fmt(t))
    print(f"현재 {t['deg']:.1f}° 기준 ±{a.degrees}° 왕복, 토크 상한 {a.torque_limit / 10:.0f}%, "
          f"속도 {a.speed} step/s, {a.cycles}회.")
    print("혼에 아무것도 연결하지 않았고 손이 떨어져 있으면 yes 입력:")
    if input().strip() != "yes":
        sys.exit("취소했어요.")
    bus.w2(a.id, TORQUE_LIMIT, a.torque_limit)
    bus.w1(a.id, ACCEL, a.accel)
    bus.w2(a.id, GOAL_SPEED, a.speed)
    bus.w2(a.id, GOAL_POS, center)       # hold where it is, so enabling torque causes no jump
    bus.w1(a.id, TORQUE_ENABLE, 1)
    peak_temp, peak_cur = t["temp"], 0.0
    for c in range(a.cycles):
        for goal in (hi, lo):
            bus.w2(a.id, GOAL_POS, goal)
            end = time.time() + max(0.5, 2 * delta / max(a.speed, 1) + 0.5)
            while time.time() < end:
                t = bus.telemetry(a.id)
                if t:
                    peak_temp, peak_cur = max(peak_temp, t["temp"]), max(peak_cur, abs(t["current_a"]))
                    print(f"[{c + 1}/{a.cycles}] goal {goal:4d}  " + fmt(t))
                    if t["temp"] >= a.max_temp:
                        raise SystemExit(f"온도 {t['temp']}°C ≥ {a.max_temp}°C, 중단해요.")
                time.sleep(0.1)
    bus.w2(a.id, GOAL_POS, center)
    time.sleep(1.0)
    print(f"완료. 최고 온도 {peak_temp}°C, 최대 전류 {peak_cur:.2f}A")

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["scan", "monitor", "move"])
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=1000000)
    p.add_argument("--id", type=int, default=1)
    p.add_argument("--max-id", type=int, default=20)
    p.add_argument("--seconds", type=float, default=0, help="monitor duration, 0 = until Ctrl+C")
    p.add_argument("--degrees", type=float, default=10.0)
    p.add_argument("--torque-limit", type=int, default=200, help="0-1000 (=0-100%%)")
    p.add_argument("--speed", type=int, default=300, help="step/s")
    p.add_argument("--accel", type=int, default=20)
    p.add_argument("--cycles", type=int, default=3)
    p.add_argument("--max-temp", type=int, default=60)
    a = p.parse_args()
    a.degrees = min(a.degrees, 45.0)
    a.torque_limit = max(0, min(a.torque_limit, 1000))
    bus = Bus(a.port, a.baud)
    try:
        {"scan": cmd_scan, "monitor": cmd_monitor, "move": cmd_move}[a.mode](bus, a)
    except KeyboardInterrupt:
        print("\n중단했어요.")
    finally:
        if a.mode != "scan":
            bus.w1(a.id, TORQUE_ENABLE, 0)
            print("토크 OFF")
        bus.port.closePort()

if __name__ == "__main__":
    main()
