#!/usr/bin/env python3
"""How stiff is one STS3215-C018? Hang known weights on an arm and see how far the horn sags. ONE servo per run.

  measure   for each weight: lifts to and lowers to 4 angles near level, then small quick steps; writes one CSV   MOTION
  analyze   stiffness kp, dry friction, load % per N.m from the CSV; damping and rotor inertia if the steps show them   no servo

    python3 stiffness.py measure --id 2 --arm-mm 100 --up 1 --grams 0,100,200,300,400,500,600,700,800 --port /dev/cu.usbmodem...
    python3 stiffness.py analyze sts_char_logs/<file>.csv

Why: logs without load give only kp / J. kp 25 with J 0.018 (what the simulations use) does not fit them; kp 25 with J 0.0013 and
kp 352 with J 0.018 both do, and policy #6 falls far more often with some pairs (mujoco_sim/README.md, section 3).

How kp is found: a position servo carries a weight by staying below its target. Each angle is approached from below and from above,
because gear friction adds to the sag when lifting and takes away when lowering; the middle of the two is the pure sag. The
SLOPE of sag over torque is 1 / kp, so the weight of the arm itself, a wrong zero and a dead band drop out.
Limit: one encoder count is 0.088 deg. At kp 25 the full weight sags 20 counts, at kp 350 only 1.5. Targets are whole counts too, so
more angles do not help, only more DIFFERENT weights do. The printed range includes this; a stiff servo gets a wide one.

The arm must be LEVEL at the start and point to the side on which the weight pulls the horn. The weight is bolted or taped tight
(on a string it swings). A soft box 20-30 mm under the weight: at a safety stop torque goes off and the weight drops onto it.
Safety stops are those of sts_char.py (temperature, voltage, load, lost reads) and the angle: more than 12 degrees from level.
Hardware: NOT_RUN. Needs numpy; measure also needs feetech-servo-sdk.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np

import sts_char as sc

G = 9.81
RAD = sc.RAD_PER_STEP
SPOTS = (-39, -13, 14, 40)                         # counts from level (+-3.5 deg)
AWAY = 45                                          # counts: where each approach starts (4 deg away)
STEP = 57                                          # counts: half of the quick steps (5 deg)
SETTLE, REST = 0.45, 0.9                           # s: moving away, standing at the spot
AVERAGE = 0.3                                      # s at the end of REST that count
MAX_TORQUE = 0.98                                  # N.m, rated torque: heavier weights are refused
STALL, VMAX = 2.94, 5.0
FIELDS = ["grams", "part", *sc.FIELDS]


def torque(grams, arm_mm):
    return grams / 1000 * G * arm_mm / 1000


# ---------------------------------------------------------------- measure
def hold_until_enter(rec, goal, text):
    """Keeps reading (so the safety stops work) while waiting for Enter. False after a safety stop."""
    print(text, flush=True)
    pressed = threading.Event()

    def wait():
        try:
            input()
        except EOFError:
            return
        pressed.set()

    threading.Thread(target=wait, daemon=True).start()
    while not pressed.is_set() and not rec.stop_reason:
        rec.sample(goal)
    return not rec.stop_reason


def one_weight(servo, rec, level, up):
    """The moves for one weight. up: +1 if larger counts lift the weight."""
    def go(count, seconds, part):
        if rec.stop_reason:
            return
        rec.part = part
        servo.w2(sc.GOAL_POS, count)
        rec.run_until(time.time() + seconds, count)

    for spot in SPOTS:
        for side, name in ((-1, "lift"), (1, "lower")):
            go(level + spot + side * up * AWAY, SETTLE, "move")
            go(level + spot, REST, name)
    go(level, 0.6, "move")
    for _ in range(3):
        go(level + STEP, 0.7, "step")
        go(level - STEP, 0.7, "step")
    go(level, 0.6, "move")


def measure(a):
    grams = [float(x) for x in a.grams.split(",")]
    if len(set(grams)) < 3 or min(grams) < 0:
        sys.exit("서로 다른 무게가 3가지 이상 필요해요 (0 포함 가능).")
    worst = torque(max(grams) + a.arm_grams / 2, a.arm_mm)
    if not worst <= MAX_TORQUE:
        sys.exit(f"가장 무거운 추에서 {worst:.2f} N·m예요. 정격 {MAX_TORQUE} N·m 이하로 줄이세요.")
    grams.sort()
    a.mode, a.degrees, a.speed, a.file, a.column = "stiffness", 2.0, 0, None, None       # stop at degrees + 10 from level
    s, rec = sc.Servo(a.port, a.baud, a.id), None
    try:
        s.torque_off()
        first = s.read()
        if first is None:
            sys.exit(f"ID {a.id}를 읽을 수 없어요.")
        level = first["pos"]
        if not 300 < level < sc.STEPS - 300:
            sys.exit("위치가 0/4095 경계에 가까워요. 가운데 맞추기(baekgu_bus.py center) 뒤에 혼을 끼우세요.")
        print(f"ID {a.id}: {level * 360 / sc.STEPS:.1f}°  {first['volt']:.1f}V  {first['temp']}°C, 가장 큰 토크 {worst:.2f} N·m")
        sc.confirm("stiffness: 지금 각도를 수평으로 보고 ±7.5° 안에서 움직여요. 아직 추는 달지 않았고, 팔이 수평이고, "
                   "서보가 단단히 고정됐고, 추가 떨어질 자리에 푹신한 상자가 있나요?")
        rec = Part(s, a, level)
        sc.enable_hold(s, a, level, rec)
        rec.run_until(time.time() + 0.5, level)
        for g in grams:
            rec.part, rec.grams = "wait", g
            if not hold_until_enter(rec, level, f"\n추 {g:g} g: " + ("추를 달지 말고 " if g == 0 else "단단히 달고 ") + "손을 뗀 뒤 Enter (약 20초 움직여요)"):
                break
            one_weight(s, rec, level, a.up)
            if rec.stop_reason:
                break
        else:
            rec.part = "wait"
            hold_until_enter(rec, level, "\n끝. 추를 떼고 Enter를 누르면 토크를 꺼요")
    except KeyboardInterrupt:
        print("\n중단했어요.")
    finally:
        s.torque_off()
        s.close()
        print("토크 OFF")
    if rec is None or not rec.rows:
        return
    path = rec.save()
    print(f"저장: {path}  ({len(rec.rows)} samples)")
    if rec.stop_reason:
        sys.exit(f"안전 정지: {rec.stop_reason}")
    analyze(path)


class Part(sc.Recorder):
    """Recorder that also notes the weight and which part of the test a sample belongs to."""
    part, grams = "wait", 0.0

    def sample(self, goal):
        r = super().sample(goal)
        if r is not None:
            r["part"], r["grams"] = self.part, self.grams
        return r

    def save(self):
        self.rows = [r for r in self.rows if r["part"] != "wait"] or self.rows[-1:]
        os.makedirs(self.a.out, exist_ok=True)
        path = os.path.join(self.a.out, f"{time.strftime('%Y%m%d_%H%M%S')}_stiffness_id{self.a.id}_{self.a.label}.csv")
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.rows)
        with open(path[:-4] + ".json", "w") as f:
            json.dump(dict(id=self.a.id, arm_mm=self.a.arm_mm, arm_grams=self.a.arm_grams, up=self.a.up, level=self.center,
                           accel=self.a.accel, torque_limit=self.a.torque_limit, **self.settings, stop_reason=self.stop_reason),
                      f, ensure_ascii=False, indent=1)
        return path


# ---------------------------------------------------------------- analyze
def read(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    with open(path[:-4] + ".json") as f:
        return rows, json.load(f)


def sags(rows, meta):
    """One line per standstill: torque of the hung weight (N.m), sag below the target (rad), 'lift' or 'lower', load %."""
    out, k = [], 0
    while k < len(rows):
        j, key = k, (rows[k]["part"], rows[k]["goal"], rows[k]["grams"])
        while j < len(rows) and (rows[j]["part"], rows[j]["goal"], rows[j]["grams"]) == key:
            j += 1
        if key[0] in ("lift", "lower"):
            end = float(rows[j - 1]["t"])
            tail = [r for r in rows[k:j] if float(r["t"]) >= end - AVERAGE]
            pos = np.mean([float(r["pos"]) for r in tail])
            tilt = (pos - meta["level"]) * RAD
            out.append((torque(float(key[2]), meta["arm_mm"]) * math.cos(tilt), meta["up"] * (float(key[1]) - pos) * RAD, key[0],
                        meta["up"] * np.mean([float(r["load_pct"]) for r in tail])))
        k = j
    return out


def line(x, y):
    """Slope, intercept and standard error of the slope."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    (b, a), dx = np.polyfit(x, y, 1), x - x.mean()
    return b, a, math.sqrt(((y - a - b * x) ** 2).sum() / max(len(x) - 2, 1) / (dx ** 2).sum())


def stiffness(points):
    """dict: kp (N.m/rad), low and high (about 95 %), friction (N.m), lift and lower (kp from one direction only), load (% per N.m)."""
    part = {n: line(*zip(*[(p[0], p[1]) for p in points if p[2] == n])) for n in ("lift", "lower")}
    slope = (part["lift"][0] + part["lower"][0]) / 2
    # rounding to whole counts is one shared error per weight (+-0.5 count, sd 0.29), however often it is measured
    level = np.array(sorted({round(p[0], 2) for p in points}))
    count = 0.29 * RAD / math.sqrt(((level - level.mean()) ** 2).sum())
    err = 2 * max(count, math.hypot(part["lift"][2], part["lower"][2]) / 2)
    kp = 1 / slope if slope > 0 else math.inf
    load = line([p[0] for p in points], [p[3] for p in points])
    return dict(kp=kp, low=1 / (slope + err) if slope + err > 0 else math.inf, high=1 / (slope - err) if slope > err else math.inf,
                friction=(part["lift"][1] - part["lower"][1]) / 2 * kp if math.isfinite(kp) else math.nan,
                lift=1 / part["lift"][0] if part["lift"][0] > 0 else math.inf,
                lower=1 / part["lower"][0] if part["lower"][0] > 0 else math.inf, load=load[0])


def respond(goal, p, inertia, load, dt=0.0005):
    """Horn angle for the goals (one per dt, rad from level): delay, acceleration-limited target, PD, friction and the weight.
    Same servo model as mujoco_sim/sysid_servo.py, with a weight on the arm. load: torque of the weight at level, sign included."""
    lag, dv = int(round(p["delay"] / dt)), p["accel"] * dt
    q = sp = goal[0]
    q -= -load / p["kp"]
    v = w = 0.0
    out = np.empty(len(goal))
    for k in range(len(goal)):
        g = goal[max(0, k - lag)]
        e = g - sp
        want = math.copysign(min(math.sqrt((0.5 * dv) ** 2 + 2 * p["accel"] * abs(e)) - 0.5 * dv, VMAX), e)
        new = v + max(-dv, min(dv, want - v))
        if (g - sp - new * dt) * e <= 0 and abs(v) <= dv:
            sp, v = g, 0.0
        else:
            sp, v = sp + new * dt, new
        tau = max(-STALL, min(STALL, p["kp"] * (sp - q) - p["kv"] * w)) + load * math.cos(q)
        w += tau / inertia * dt
        rub = p["friction"] / inertia * dt
        w = 0.0 if abs(w) <= rub else w - math.copysign(rub, w)
        q += w * dt
        out[k] = q
    return out


def step_logs(rows, meta):
    """[(hung mass kg, times, goals rad, angles rad)] of the quick steps, on a 0.5 ms grid."""
    out = []
    for g in sorted({float(r["grams"]) for r in rows}):
        r = [x for x in rows if x["part"] == "step" and float(x["grams"]) == g]
        if len(r) < 50:
            continue
        t, goal, pos = (np.array([float(x[k]) for x in r]) for k in ("t", "goal", "pos"))
        grid = np.arange(0, t[-1] - t[0], 0.0005)
        held = np.clip(np.searchsorted(t - t[0], grid, side="right") - 1, 0, None)
        out.append((g / 1000, grid, (goal[held] - meta["level"]) * RAD, (np.interp(grid, t - t[0], pos) - meta["level"]) * RAD))
    return out


def dynamics(logs, meta, kp, friction, inertias=(0.0007, 0.0013, 0.0025, 0.005, 0.009, 0.018, 0.028)):
    """Error (deg RMS) of the best damping for each rotor inertia, kp and friction given: [(J, kv, error)].
    A hung weight adds a KNOWN inertia m * arm^2, so unlike without load the inertia can show. accel and delay are fitted on the way."""
    arm, up, res = meta["arm_mm"] / 1000, meta["up"], []
    # leave out the first swing: it starts from wherever the last move ended
    use = [(m, goal, q) for m, _, goal, q in logs]

    def err(J, kv, accel, delay):
        p = dict(kp=kp, kv=kv, friction=max(friction, 0.0), accel=accel, delay=delay)
        e = []
        for m, goal, q in use:
            sim = respond(goal, p, J + m * arm ** 2, -up * m * G * arm)
            d = (sim - q)[1400:]
            e.append(np.mean((d - d.mean()) ** 2))
        return math.degrees(math.sqrt(np.mean(e)))

    for J in inertias:
        crit = 2 * math.sqrt(kp * J)
        best = min((err(J, z * crit, 45.0, 0.038), z * crit) for z in (0.05, 0.1, 0.2, 0.4, 0.8, 1.5))
        x, f, size = [best[1], 45.0, 0.038], best[0], [0.35, 0.15, 0.12]
        for _ in range(7):                               # one value at a time, smaller and smaller moves
            for i in range(3):
                for sign in (1, -1):
                    y = list(x)
                    y[i] *= 1 + sign * size[i]
                    new = err(J, *y)
                    if new < f:
                        x, f = y, new
                        break
            size = [s * 0.6 for s in size]
        res.append((J, x[0], f))
    return res


def analyze(path, dynamic=True):
    rows, meta = read(path)
    if meta.get("stop_reason"):
        print(f"주의: 안전 정지로 끝난 기록이에요 ({meta['stop_reason']})")
    points = sags(rows, meta)
    weights = sorted({float(r["grams"]) for r in rows})
    if len(weights) < 3:
        sys.exit("무게가 3가지 이상인 기록이 필요해요.")
    print(f"\nID {meta['id']}, 팔 {meta['arm_mm']:g} mm\n무게 g  토크 N·m  처짐 ° (올리며 / 내리며)  부하 % (올리며 / 내리며)")
    for g in weights:
        near = [p for p in points if abs(p[0] - torque(g, meta["arm_mm"])) < 0.02 * torque(g, meta["arm_mm"]) + 1e-6]
        v = {n: np.mean([(math.degrees(p[1]), p[3]) for p in near if p[2] == n], 0) for n in ("lift", "lower")}
        print(f"{g:6g}  {torque(g, meta['arm_mm']):8.3f}  {v['lift'][0]:+7.2f} / {v['lower'][0]:+.2f}          {v['lift'][1]:+6.1f} / {v['lower'][1]:+.1f}")
    r = stiffness(points)
    if r["kp"] <= 0 or not math.isfinite(r["kp"]):
        print("\n무게를 더해도 처짐이 늘지 않아요. --up 부호, 추가 당기는 쪽, 팔 고정을 확인하세요.")
        return r, None
    print(f"\n강성 kp {r['kp']:.0f} N·m/rad (약 95 % 범위 {r['low']:.0f}~{r['high']:.0f}), 올릴 때만 {r['lift']:.0f}, 내릴 때만 {r['lower']:.0f}"
          f"\n마찰 {max(r['friction'], 0):.2f} N·m (대략값, 엔코더 한 칸보다 작은 차이는 안 보임), 부하 표시 {r['load']:.0f} % / N·m (정지 토크 {STALL}로 나눈 값이면 {100 / STALL:.0f})")
    if not 0.67 < r["lift"] / r["lower"] < 1.5:
        print("올릴 때와 내릴 때가 1.5배 넘게 달라요: 추가 가벼울 때 데드밴드나 마찰에 걸린 것일 수 있어요. 올릴 때 값을 더 믿으세요.")
    print(f"무부하 기록의 비율 kp / J = 19 600에서: J = {r['kp'] / 19600:.4f} ({r['low'] / 19600:.4f}~{r['high'] / 19600:.4f}) kg·m²")
    dyn = None
    if dynamic:
        logs = step_logs(rows, meta)
        if logs:
            dyn = dynamics(logs, meta, r["kp"], r["friction"])
            print("\n빠른 계단으로 본 관성 (위 비율과 따로 확인)\n      J      kv   오차 °")
            low = min(e for *_, e in dyn)
            for J, kv, e in dyn:
                print(f"  {J:.4f}  {kv:6.2f}   {e:.3f}{'   <- 가장 잘 맞음' if e == low else ''}")
            near = [J for J, _, e in dyn if e < 1.15 * low]
            print(f"거의 똑같이 맞는 관성: {min(near)}~{max(near)}" + ("" if len(near) < 3 else ". 넓으면 이 기록으로는 관성을 못 정해요."))
    return r, dyn


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="what", required=True)
    m = sub.add_parser("measure")
    m.add_argument("--id", type=int, required=True)
    m.add_argument("--port", default="/dev/ttyACM0")
    m.add_argument("--baud", type=int, default=1_000_000)
    m.add_argument("--arm-mm", type=float, required=True, help="horn axis to the middle of the weight, measured with calipers")
    m.add_argument("--arm-grams", type=float, default=0.0, help="weight of the arm itself, only for the torque limit")
    m.add_argument("--grams", default="0,100,200,300,400,500,600,700,800",
                   help="hung weights, from a kitchen scale: many different ones, that is what beats the encoder rounding")
    m.add_argument("--up", type=int, choices=(1, -1), required=True, help="+1 if larger counts LIFT the arm (turn it by hand with sts_char.py log)")
    m.add_argument("--accel", type=int, default=254)
    m.add_argument("--torque-limit", type=int, default=1000, help="as in the unloaded logs; less would change what is measured")
    m.add_argument("--max-temp", type=int, default=60)
    m.add_argument("--temp-hold-s", type=float, default=0.5)
    m.add_argument("--min-volt", type=float, default=10.5)
    m.add_argument("--max-volt", type=float, default=12.8)
    m.add_argument("--max-load", type=float, default=80.0)
    m.add_argument("--label", default="run")
    m.add_argument("--out", default="sts_char_logs")
    z = sub.add_parser("analyze")
    z.add_argument("csv")
    a = p.parse_args()
    measure(a) if a.what == "measure" else analyze(a.csv)


if __name__ == "__main__":
    main()
