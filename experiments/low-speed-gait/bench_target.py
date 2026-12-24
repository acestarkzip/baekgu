#!/usr/bin/env python3
"""Bench target for ONE unloaded servo: what the front-left thigh and knee servos do in the 0.1 m/s crawl.

  make     write bench_target_crawl.csv (50 Hz, degrees at the servo horn, 0 = stance pose = where the servo starts)
           and print how the servo model of low_speed_gait_check.py should follow it
  compare  fit acceleration limit and delay of that model to a log of  sts_char.py track

    python3 bench_target.py make
    python3 bench_target.py compare --log <..._track_id2_....csv>

The knee column is the crank angle of the knee servo through the D2 linkage (servo_map.Linkage), not the knee joint.
No hardware access here. The numbers printed by make are model predictions, not measurements.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1] / p) for p in ("mujoco_sim", "robot/deploy")]
from low_speed_gait_check import crawl, profile  # noqa: E402
from servo_map import STANCE, Linkage  # noqa: E402

OUT = HERE / "bench_target_crawl.csv"
DT, PERIOD, CYCLES, FADE = 0.02, 1.8, 4, 1.0        # s; the crawl ramps in over its first period, fades out at the end
COLUMNS = ("thigh_deg", "knee_servo_deg")
STEP = 360 / 4096                                    # deg per encoder step


def targets():
    t = np.arange(0, PERIOD * CYCLES + DT / 2, DT)
    q = np.array([crawl(0.1, period=PERIOD)(x)[:3] for x in t])                       # lf: shoulder, thigh, knee
    q0 = np.array([STANCE["shoulder"], STANCE["thigh"], STANCE["knee"]])
    blend = np.minimum(1, t / PERIOD) * np.minimum(1, (t[-1] - t) / FADE)             # start and end at the stance pose
    q = q0 + (q - q0) * blend[:, None]
    knee = Linkage().motor(q[:, 1], q[:, 2])
    return t, np.degrees(np.column_stack([q[:, 1] - q0[1], knee - knee[0]]))


def follow(goal_deg, accel, delay_s, dt=0.001, every=20):
    """Setpoint of the servo model, one value per ms, for goals given every `every` ms."""
    goal = np.radians(np.repeat(goal_deg, every))
    lag, sp, v, out = int(round(delay_s / dt)), goal[:1].copy(), np.zeros(1), np.empty(len(goal))
    for k in range(len(goal)):
        sp, v = profile(sp, v, goal[max(0, k - lag)], accel, dt)
        out[k] = sp[0]
    return np.degrees(out)


def lag_and_error(goal, pos, dt=0.001):
    """Delay (ms) that lines pos up best with goal, RMS and largest difference without shifting (deg)."""
    n = len(goal)
    best = min(range(0, 400, 2), key=lambda d: float(np.mean((pos[d:] - goal[:n - d]) ** 2)))
    e = pos - goal
    return best * dt * 1000, float(np.sqrt(np.mean(e ** 2))), float(np.abs(e).max())


def make():
    t, y = targets()
    with open(OUT, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(("t_s",) + COLUMNS)
        w.writerows([f"{a:.2f}", f"{b:.3f}", f"{c:.3f}"] for a, (b, c) in zip(t, y))
    print(f"{OUT.name}: {len(t)} rows, {t[-1]:.1f} s")
    for k, name in enumerate(COLUMNS):
        v = np.gradient(np.radians(y[:, k]), DT)
        print(f"  {name:15s} {y[:, k].min():+.1f}..{y[:, k].max():+.1f} deg, up to {np.abs(v).max():.1f} rad/s and "
              f"{np.abs(np.gradient(v, DT)).max():.0f} rad/s^2")
        for accel in (8.7, 19.5, 26, 39, 60):
            goal = np.repeat(y[:, k], 20)
            lag, rms, top = lag_and_error(goal, follow(y[:, k], accel, 0.03))
            print(f"    model, accel {accel:4.1f} rad/s^2, delay 30 ms: lag {lag:3.0f} ms, error RMS {rms:4.1f}, max {top:4.1f} deg")


def load_log(path):
    """sts_char track log -> goal and position (deg from the start) every ms, from the first goal change on."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t, goal, pos = (np.array([float(r[k]) for r in rows]) for k in ("t", "goal", "pos"))
    start = goal[0]
    moving = np.flatnonzero(goal != start)
    if not len(moving):
        raise SystemExit("이 로그에는 움직인 목표가 없어요 (track 기록인지 확인).")
    grid = np.arange(t[moving[0]], t[-1], 0.001)
    held = goal[np.searchsorted(t, grid, side="right") - 1]
    return (held - start) * STEP, (np.interp(grid, t, pos) - start) * STEP


def compare(path):
    goal, pos = load_log(path)
    lag, rms, top = lag_and_error(goal, pos)
    print(f"measured: lag {lag:.0f} ms, error RMS {rms:.1f}, max {top:.1f} deg")

    def miss(a, d):
        return float(np.sqrt(np.mean((follow(goal, a, d, every=1) - pos) ** 2)))
    fits = sorted((miss(a, d), a, d) for a in (6, 8.7, 12, 15, 19.5, 26, 32, 39, 50, 60, 80) for d in (0.01, 0.03, 0.05))
    r, a, d = min((miss(a, d), a, d) for a in np.linspace(0.8, 1.25, 7) * fits[0][1] for d in np.arange(0.005, 0.066, 0.005))
    print(f"best model: accel {a:.0f} rad/s^2, delay {d * 1000:.0f} ms (left over: RMS {r:.1f} deg)")
    if r > 0.25 * float(np.std(goal)):
        print("  the acceleration-limit model does not describe this log well: do not use the fitted value")
    return a, d, r


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["make", "compare"])
    p.add_argument("--log")
    a = p.parse_args()
    if a.mode == "make":
        make()
    elif a.log:
        compare(a.log)
    else:
        p.error("compare needs --log")
