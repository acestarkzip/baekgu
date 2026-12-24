"""BAEKGU joint target clip = mechanical working range of the leg (2026-12-23).

Run from the repo root (~/baekgu-repo) after the other patches, before the next training. Idempotent:
    python3 dev/tests/gait-c018/apply_joint_range.py             # thigh -0.05..+0.70, knee -1.20..-0.30 rad
    python3 dev/tests/gait-c018/apply_joint_range.py --restore   # old clip (thigh -0.253..1.475, knee -1.504..-0.294)

Why: the clip from apply_knee_back.py is 0.9 x the URDF range, but the leg CAD (PR 31) is checked for
clearance only in the working range, with provisional stops 0.02 rad outside it (thigh +0.72, knee -0.28).
Reference trot (thigh +-0.16, knee lift 0.40) + residual (+-0.25) around the stance can ask for thigh
+0.76 rad, past the stop; the slow trot (thigh +-0.25) for -0.15..+0.85.
Only the target clip changes: URDF limits, physics, stance and rewards stay. The exported policy carries the
clip (export_policy.py), so the robot runtime follows. dev/hardware/deploy/servo_map.py WORK_RANGE holds the
same numbers and guards the robot side; test_deploy.py checks that the two stay equal.
Policies trained before this (candidate #2) used the old clip: re-evaluate them before reuse.
"""
import argparse
import re
import sys
from pathlib import Path

WORK = {"thigh": (-0.05, 0.70), "shin": (-1.20, -0.30)}         # rad
OLD = {"thigh": (-0.253, 1.475), "shin": (-1.504, -0.294)}


def set_clip(text, limits):
    """flat_env_cfg.py text with the thigh and shin clip of the joint action replaced."""
    for joint, (lo, hi) in limits.items():
        text, n = re.subn(rf'("\.\*_{joint}": )\(-?[0-9.]+, -?[0-9.]+\)', rf"\g<1>({lo}, {hi})", text)
        if n != 1:
            raise ValueError(f"expected one .*_{joint} clip, found {n} (apply_knee_back.py first)")
    return text


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--restore", action="store_true", help="put the old clip back")
    a = ap.parse_args()
    env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
    if not env.exists():
        sys.exit("run from the repo root")
    limits = OLD if a.restore else WORK
    try:
        env.write_text(set_clip(env.read_text(), limits))
    except ValueError as e:
        sys.exit(str(e))
    print(f"patched: joint target clip thigh {limits['thigh']}, knee {limits['shin']} rad")


if __name__ == "__main__":
    main()
