#!/usr/bin/env python3
"""Insurance targets for ONE unloaded servo (sts_char.py track, 50 Hz like the policy), so later gait or
training changes can be checked against data we already have instead of a new bench session.

  python3 make_targets.py          # writes the CSVs below next to this file
  python3 make_targets.py check    # also runs sts_char.load_targets on each (refuses jumps > 8 deg/step, > 45 deg)

  sine_5deg.csv   +-5 deg at 1, 2, 4, 6, 8 Hz   (3 s each, 0.5 s fade in/out): small-signal gain and phase
  sine_15deg.csv  +-15 deg at 0.5, 1, 2, 3, 4 Hz                                : large-signal (accel/speed limits)
  trot.csv        0.5 s trot (the #2/#6 gait reference of gait_prior.py: knee lift 0.40 rad half-sine in the
                  0.25 s swing, thigh sweep +-0.16 rad), 8 cycles, columns thigh_deg / knee_deg.
                  These are JOINT angles, not the D2 knee-servo crank angle: an upper bound on what the
                  servo must follow, not the exact command.
Each file starts and ends at 0 (the servo's current position). No hardware access here.
"""
import csv
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DT = 0.02


def ramp(t, t0, t1, fade=0.5):
    return max(0.0, min(1.0, (t - t0) / fade, (t1 - t) / fade))


def sine_file(name, amp, freqs, seg=3.0, gap=0.5):
    rows, t = [], 0.0
    for f in freqs:
        n = int(round(seg / DT))
        for k in range(n):
            tt = k * DT
            rows.append((round(t + tt, 3), round(amp * ramp(tt, 0, seg) * math.sin(2 * math.pi * f * tt), 3), f))
        t += seg
        for k in range(int(round(gap / DT))):
            rows.append((round(t + k * DT, 3), 0.0, 0))
        t += gap
    rows.append((round(t, 3), 0.0, 0))
    write(name, ("t_s", "deg", "freq_hz"), rows)


def trot_file(name, period=0.5, lift=0.40, sweep=0.16, cycles=8):
    rows, total = [], period * (cycles + 2)
    for k in range(int(round(total / DT)) + 1):
        t = k * DT
        g = ramp(t, 0, total, fade=period)
        s = (t / period) % 1.0
        knee = 0.0 if s < 0.5 else -lift * math.sin(math.pi * (s - 0.5) / 0.5)
        thigh = sweep * math.sin(2 * math.pi * s)
        rows.append((round(t, 3), round(math.degrees(g * thigh), 3), round(math.degrees(g * knee), 3)))
    write(name, ("t_s", "thigh_deg", "knee_deg"), rows)


def write(name, head, rows):
    with open(HERE / name, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    print(f"{name}: {len(rows)} rows, {rows[-1][0]:.1f} s")


if __name__ == "__main__":
    sine_file("sine_5deg.csv", 5.0, (1, 2, 4, 6, 8))
    sine_file("sine_15deg.csv", 15.0, (0.5, 1, 2, 3, 4))
    trot_file("trot.csv")
    if sys.argv[1:] == ["check"]:
        sys.path.insert(0, str(HERE.parents[2] / "hardware/sts_bus"))
        from sts_char import load_targets
        for name, col in (("sine_5deg.csv", "deg"), ("sine_15deg.csv", "deg"), ("trot.csv", "thigh_deg"), ("trot.csv", "knee_deg")):
            ts, deg = load_targets(str(HERE / name), col)
            print(f"check {name} {col}: OK, {len(ts)} targets, {min(deg):+.1f}..{max(deg):+.1f} deg")
