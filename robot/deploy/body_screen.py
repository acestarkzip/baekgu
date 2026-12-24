#!/usr/bin/env python3
"""Body screen: what the 12 servos report (temperature, load, voltage), live on the phone and saved to CSV.

READ ONLY: it writes nothing to the servos, not even torque OFF, so it can neither move nor stop them. If you need
torque OFF, use baekgu_bus.py monitor. Do not run it together with another program on the same USB port.

  python3 body_screen.py --demo                                             # made-up values, no servo needed
  python3 body_screen.py --front /dev/cu.usbmodem5C940839481 --rear /dev/cu.usbmodem5C931314801
  python3 body_screen.py --front /dev/ttyACM0                               # one board: the other six show "no answer"

Open the printed address on a phone in the same Wi-Fi. The CSV goes to sts_char_logs/ (not in Git).
Needs feetech-servo-sdk for real servos; --demo needs only Python.
"""
from __future__ import annotations

import argparse
import math
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "phone"), str(HERE.parents[0] / "sts_bus")]
from body_state import BodyLog, BodyState  # noqa: E402
from joints import ALL, BUSES  # noqa: E402
from phone_server import CommandSource, lan_ip, serve  # noqa: E402


class DemoServos:
    """Made-up readings: one knee warms up to a rest and cools again, with the false readings real servos show."""
    PERIOD = 60.0

    def __init__(self, seed=0):
        self.rng = random.Random(seed)

    def read(self, t):
        u, out = 0.5 - 0.5 * math.cos(2 * math.pi * t / self.PERIOD), {}
        for i, joint in ALL.items():
            temp = 33 + i % 4 + (22 * u if joint == "rb_shin" else 6 * u)
            if self.rng.random() < 0.01:
                temp = self.rng.choice((80, 120, 150))
            load = {"shoulder": 6, "thigh": 18, "shin": 24}[joint[3:]] + 8 * math.sin(3 * t + i) * (joint[3:] != "shoulder")
            out[i] = dict(pos=2048, temp=round(temp), volt=round(12.1 - 0.1 * u + self.rng.choice((0, 0.1)), 1),
                          load_pct=round(load, 1), current_a=0.0)
        return out

    def close(self):
        pass


class RealServos:
    def __init__(self, ports, baud=1_000_000):
        import bus_bench
        self.buses = [bus_bench.Bus(port, baud, list(BUSES[name])) for name, port in ports.items() if port]
        self.skip = {}                                   # silent servo -> time of the next try
        self.now = time.monotonic

    def read(self, t):
        """One sync read per board. The SDK gives up at the first silent servo, so such a servo is left out of the
        sync read and tried again twice per second: the others stay on the screen."""
        out = {i: None for i in ALL}
        for bus in self.buses:
            now = self.now()
            asked = [i for i in bus.ids if self.skip.get(i, 0) <= now]
            while asked:
                got = bus.sync_read(asked)
                out.update(got)
                silent = next((i for i in asked if i not in got), None)
                if silent is None:
                    break
                self.skip[silent] = self.now() + 0.5
                asked = asked[asked.index(silent) + 1:]
        return out

    def close(self):
        for bus in self.buses:
            bus.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--front", help="port of the board with IDs 1-6")
    p.add_argument("--rear", help="port of the board with IDs 7-12")
    p.add_argument("--demo", action="store_true", help="made-up values, no servo")
    p.add_argument("--port", type=int, default=8080, help="port of the web page")
    p.add_argument("--hz", type=float, default=10.0)
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    p.add_argument("--out", default="sts_char_logs")
    a = p.parse_args()
    if a.demo == bool(a.front or a.rear):
        p.error("--demo 또는 --front/--rear 중 하나를 주세요")
    if not 1 <= a.hz <= 50:
        p.error("--hz 1~50")
    servos = DemoServos() if a.demo else RealServos({"front": a.front, "rear": a.rear})
    view = "demo" if a.demo else "live"
    body, src = BodyState(), CommandSource()
    log = BodyLog(a.out, label=f"body_{view}", hz=a.hz, meta=dict(source=view, front=a.front, rear=a.rear))
    src.set_body(body.snapshot(), view)
    httpd, token = serve(src, a.port)
    print(f"휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{httpd.server_address[1]}/?k={token}")
    print(("가짜 값으로 보여 줘요 (서보 연결 없음)." if a.demo else "읽기만 해요: 서보에 아무것도 쓰지 않아요.") + " Ctrl+C로 종료.")
    t0, k, note = time.monotonic(), 0, None
    try:
        while a.seconds <= 0 or time.monotonic() - t0 < a.seconds:
            now = time.monotonic() - t0
            readings = servos.read(now)
            care = body.update(readings, now)
            src.set_body(body.snapshot(), view)
            log.write(now, readings, "VIEW", care)
            if care.note != note:
                note = care.note
                print(f"{now:7.1f}s  {care.level:4s}  {note}", flush=True)
            k = max(k + 1, int((time.monotonic() - t0) * a.hz))
            time.sleep(max(0.0, t0 + k / a.hz - time.monotonic()))
    except KeyboardInterrupt:
        print("\n중단했어요.")
    finally:
        httpd.shutdown()
        servos.close()
        log.close()
        print(f"저장: {log.path}" + (f" (저장 실패: {log.error})" if log.error else "") + (f", 빠진 줄 {log.dropped}" if log.dropped else ""))


if __name__ == "__main__":
    main()
