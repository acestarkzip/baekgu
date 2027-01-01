#!/usr/bin/env python3
"""BAEKGU zero-jig calibration capture: torque OFF, read-only (never moves a servo).

With every leg held in the zero jig, this reads all 12 encoders
for ~2 s, checks each one is steady, and writes the calibration CSV that
robot/deploy loads (step_c template columns). The jig pose depends on the leg (--robot):
  unit1 (default)  shoulder 0, thigh 0.5179, knee -1.0634 rad = the assembled STEP of hardware/yertle_c018; unit1.py loads it
  d2               shoulder 0, thigh 0.35, knee -0.52 rad (experiments/gait-c018/linkage/step_c/servo_zero_definition.md).
                   Unit 1 cannot reach this pose: its knee stop comes first. Do not force it.

  zero   record reference_encoder_count per joint (sign column left as is)
  sign   per joint, YOU move the link a little in the + direction by hand, torque off;
         the tool records physical_sign from the count change. Only if hand-moving the
         geared servo is acceptable (check supplier guidance; move gently, small angle).
         + directions (URDF): shoulder = foot moves to the robot's LEFT,
                              thigh = foot moves BACKWARD, knee = knee STRAIGHTENS.
  show   print the CSV and what is still missing

  python3 capture_zero.py zero --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
  python3 capture_zero.py sign --front /dev/ttyACM0 --rear /dev/ttyACM1 --out calibration.csv
"""
import argparse
import csv
import math
import os
import statistics
import sys
import time

from joints import BUSES

STANCES = {"unit1": {"shoulder": 0.0, "thigh": 0.5179, "knee": -1.0634},      # same as robot/deploy/unit1.py
           "d2": {"shoulder": 0.0, "thigh": 0.35, "knee": -0.52}}             # same as robot/deploy/servo_map.py
HINT = {"shoulder": "발끝이 로봇 왼쪽(+y)으로", "thigh": "발끝이 뒤쪽(-x)으로", "knee": "무릎이 펴지는 쪽으로"}
COLS = ["leg", "axis", "serial_id", "reference_q_rad", "reference_encoder_count", "physical_sign",
        "observed_positive_direction", "verified_range_rad", "notes"]
MAX_SPREAD = 4        # counts (about 0.35 deg) between samples while held in the jig
MIN_MOVE = 20         # counts (about 1.8 deg) for a sign decision
MAX_MOVE = 400        # counts (about 35 deg): more than this means the wrong joint or a jig slip


def leg_axis(joint):
    leg, part = joint.split("_")
    return leg, ("knee" if part == "shin" else part)


def steady_count(samples):
    """Median of readings if steady; raises if a read failed or the joint moved."""
    if not samples or any(s is None for s in samples):
        raise ValueError("읽기 실패가 있었어요 (배선/전원 확인)")
    if max(samples) - min(samples) > MAX_SPREAD:
        raise ValueError(f"값이 흔들려요 ({min(samples)}~{max(samples)}): 지그 고정 확인")
    return int(statistics.median(samples))


def sign_from(before, after):
    d = after - before
    if d > 2048:          # crossed the 4095/0 wrap
        d -= 4096
    elif d < -2048:
        d += 4096
    if abs(d) < MIN_MOVE:
        raise ValueError(f"움직임이 너무 작아요 ({d} counts)")
    if abs(d) > MAX_MOVE:
        raise ValueError(f"움직임이 너무 커요 ({d} counts): 관절이 맞는지 확인")
    return 1 if d > 0 else -1, d


def load(path, stance=STANCES["unit1"]):
    rows = {}
    if os.path.exists(path):
        with open(path) as f:
            for r in csv.DictReader(f):
                rows[(r["leg"].strip().lower(), r["axis"].strip().lower())] = r
    for joints in BUSES.values():
        for j in joints.values():
            leg, axis = leg_axis(j)
            rows.setdefault((leg, axis), {c: "" for c in COLS} | {"leg": leg.upper(), "axis": axis,
                                                                 "reference_q_rad": stance[axis]})
    for (leg, axis), r in rows.items():
        if abs(float(r["reference_q_rad"] or stance[axis]) - stance[axis]) > 1e-6:
            raise ValueError(f"{path}: {leg}_{axis}의 영점 자세가 {r['reference_q_rad']} rad라 다른 로봇의 파일이에요 (--robot 확인)")
    return rows


def save(rows, path):
    order = [(l, a) for l in ("lf", "rf", "lb", "rb") for a in ("shoulder", "thigh", "knee")]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLS, extrasaction="ignore")
        w.writeheader()
        for k in order:
            w.writerow(rows[k])


def missing(rows):
    out = []
    for (leg, axis), r in rows.items():
        if not str(r["reference_encoder_count"]).strip():
            out.append(f"{leg}_{axis}: 영점")
        if str(r["physical_sign"]).strip() not in ("1", "-1", "+1"):
            out.append(f"{leg}_{axis}: 부호")
    return out


def sample(read, ids, n=20, dt=0.1):
    got = {i: [] for i in ids}
    for _ in range(n):
        for i in ids:
            got[i].append(read(i))
        time.sleep(dt)
    return got


def do_zero(read_by_bus, rows, stamp):
    errors = []
    for name, joints in BUSES.items():
        got = sample(read_by_bus[name], list(joints))
        for i, j in joints.items():
            leg, axis = leg_axis(j)
            try:
                n = steady_count(got[i])
            except ValueError as e:
                errors.append(f"ID {i} {j}: {e}")
                rows[(leg, axis)]["reference_encoder_count"] = ""   # never keep an older zero
                continue
            rows[(leg, axis)]["reference_encoder_count"] = n
            rows[(leg, axis)]["notes"] = f"zero {stamp} ID {i}"
            print(f"  ID {i:2d} {j:12s} {n:5d}")
    return errors


def do_sign(read_by_bus, rows, ask=input):
    for name, joints in BUSES.items():
        read = read_by_bus[name]
        for i, j in joints.items():
            leg, axis = leg_axis(j)
            if ask(f"{j} (ID {i}): 손을 떼고 Enter (s = 건너뛰기) ").strip() == "s":
                continue
            before = steady_count([read(i) for _ in range(5)])
            ask(f"  {HINT[axis]} 조금(5~20도) 움직여 잡은 채 Enter ")
            after = steady_count([read(i) for _ in range(5)])
            try:
                s, d = sign_from(before, after)
            except ValueError as e:
                print(f"  {e} -> 기록 안 함")
                continue
            rows[(leg, axis)]["physical_sign"] = s
            rows[(leg, axis)]["observed_positive_direction"] = f"{HINT[axis]}: {d:+d} counts"
            print(f"  부호 {s:+d} ({d:+d} counts)")


def open_reads(a):
    from baekgu_bus import PRESENT_POS, Bus
    buses = {"front": Bus(a.front), "rear": Bus(a.rear)}
    for name, bus in buses.items():
        bus.torque_off(list(BUSES[name]))
    return buses, {n: (lambda i, b=b: b.r2(i, PRESENT_POS)) for n, b in buses.items()}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["zero", "sign", "show"])
    p.add_argument("--front", default="/dev/ttyACM0")
    p.add_argument("--rear", default="/dev/ttyACM1")
    p.add_argument("--out", default="calibration.csv")
    p.add_argument("--robot", choices=list(STANCES), default="unit1", help="which leg, so which jig pose")
    a = p.parse_args()
    stance = STANCES[a.robot]
    try:
        rows = load(a.out, stance)
    except ValueError as e:
        sys.exit(str(e))
    if a.mode != "show":
        buses, reads = open_reads(a)
        try:
            if a.mode == "zero":
                print(f"{a.robot} 영점 자세: 어깨 0도, 허벅지 {math.degrees(stance['thigh']):.1f}도, 무릎 {math.degrees(stance['knee']):.1f}도")
                print("네 다리가 모두 영점 지그에 고정돼 있어야 해요. 토크 OFF 확인. 진행하려면 yes:")
                if input().strip() != "yes":
                    sys.exit("취소했어요.")
                errs = do_zero(reads, rows, time.strftime("%Y-%m-%d %H:%M"))
                for e in errs:
                    print("  !", e)
            else:
                do_sign(reads, rows)
        finally:
            for name, bus in buses.items():
                bus.torque_off(list(BUSES[name]))
                bus.close()
        save(rows, a.out)
        print(f"저장: {a.out}")
    for r in load(a.out, stance).values():
        print(f"  {r['leg']:2s} {r['axis']:8s} count {str(r['reference_encoder_count']):>5s}  sign {str(r['physical_sign']):>2s}")
    m = missing(load(a.out, stance))
    print("남은 항목: " + (", ".join(m) if m else "없음 (robot/deploy에서 사용 가능)"))


if __name__ == "__main__":
    main()
