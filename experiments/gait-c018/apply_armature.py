"""Add joint-side rotor inertia (armature) to the BAEKGU leg actuators for training.

The Isaac model had no rotor inertia. With 0.018-0.028 kg*m^2 policy #2 falls
hundreds of times even without an acceleration limit (eval --armature, PR 100),
so training must see it. 0.018 = upper bound from our current logs, 0.028 =
SO-ARM100 STS3215 MuJoCo value (7.4 V model); C018 not measured.

Run from the repo root, after the other patches. Idempotent.
    python3 experiments/gait-c018/apply_armature.py --armature 0.018
    python3 experiments/gait-c018/apply_armature.py --restore
"""
import argparse
import re
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--armature", type=float, default=0.018, help="kg*m^2, joint side")
ap.add_argument("--restore", action="store_true", help="remove the armature line")
a = ap.parse_args()
p = Path("isaac_lab/yertle_cfg.py")
if not p.exists():
    sys.exit("run from the repo root")
s = p.read_text()
s = re.sub(r"\n[ \t]*armature=[^\n]*# BAEKGU armature", "", s)
if not a.restore:
    m = re.search(r'\n([ \t]*)"legs": ImplicitActuatorCfg\(\n', s)
    if not m:
        sys.exit('no "legs": ImplicitActuatorCfg( in yertle_cfg.py')
    ind = m.group(1) + "    "
    s = s[:m.end()] + f"{ind}armature={a.armature},  # BAEKGU armature\n" + s[m.end():]
p.write_text(s)
print("restored (no armature)" if a.restore else f"patched: armature {a.armature} kg*m^2 on legs")
