"""BAEKGU slower, lower trot reference for the measured servo acceleration (2026-12-23, retrain #5).

Why: with the measured setpoint acceleration (8.7 or 19.5 rad/s^2) the 0.5 s trot reference
(knee 0.40 rad half-sine in a 0.25 s swing) needs about 0.40 * (pi/0.25)^2 = 63 rad/s^2, and the
policies trained under it did not walk (retrains #3, #4). A sine lift L in swing time T needs
L * (pi/T)^2: period 0.8 s (T 0.4 s) with L 0.30 rad needs about 18.5 rad/s^2, inside 19.5.

Run from the repo root (~/baekgu-repo) after apply_servo_profile.py. Edits isaac_lab/gait_prior.py
in place (idempotent; values are set, not added). Usage:
    python3 /tmp/g/apply_gait_slow.py                 # period 0.8, lift 0.30
    python3 /tmp/g/apply_gait_slow.py --period 0.5 --lift 0.40   # restore the old reference
Changes:
  * PERIOD_S: trot cycle (phase observation, contact pattern, reference, residual action)
  * SHIN_LIFT: knee bend at mid-swing
  * THIGH_SWING: fore-aft sweep at 0.30 m/s, scaled with period (same stroke per second, 0.25 cap)
  * swing_clearance target: scaled with lift (0.035 m at 0.40 rad)
The exported policy carries period and lift (export_policy.py), so the robot runtime follows.
New teacher training, then distill again.
"""
import argparse
import math
import re
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--period", type=float, default=0.8)
ap.add_argument("--lift", type=float, default=0.30)
a = ap.parse_args()
p = Path.cwd() / "isaac_lab/gait_prior.py"
if not p.exists():
    sys.exit("run from the repo root (isaac_lab/gait_prior.py not found)")
s = p.read_text()
swing = min(0.16 * a.period / 0.5, 0.25)
clear = 0.035 * a.lift / 0.40
subs = [
    (r"^PERIOD_S = [0-9.]+", f"PERIOD_S = {a.period}"),
    (r"^THIGH_SWING = [0-9.]+", f"THIGH_SWING = {swing:.3f}"),
    (r"^SHIN_LIFT = [0-9.]+", f"SHIN_LIFT = {a.lift}"),
    (r"(period: float = PERIOD_S, target: float = )[0-9.]+", rf"\g<1>{clear:.4f}"),
]
for pat, rep in subs:
    s, n = re.subn(pat, rep, s, count=1, flags=re.M)
    if n != 1:
        sys.exit(f"pattern not found in gait_prior.py: {pat}")
p.write_text(s)
need = a.lift * (math.pi / (a.period / 2)) ** 2
print(f"patched gait_prior.py: period {a.period} s, lift {a.lift} rad, thigh swing {swing:.3f} rad, "
      f"clearance target {clear*100:.1f} cm; needed knee accel about {need:.1f} rad/s^2")
