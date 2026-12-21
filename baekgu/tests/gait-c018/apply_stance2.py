"""BAEKGU stance 2 (2026-12-21): straighter knees, one change (stance + matching height target).

Run from the repo root (~/baekgu-repo) after apply_sim_fix2.py. Idempotent.
stand_pose_test.py (zero action, fixed physics, nominal mass), max standing torque / rated:
  thigh 0.60 / shin -0.90 (current) 102%  height 0.234
  thigh 0.50 / shin -0.73            88%  height 0.244
  thigh 0.45 / shin -0.66            80%  height 0.247
  thigh 0.35 / shin -0.52            60%  height 0.254   <- chosen
  thigh 0.25 / shin -0.37            30%  height 0.259   (only 0.08 rad from the shin clip
                                                          -0.294 and near straight: kept as backup)
Trot puts the body on two legs at a time, so the standing knee torque sets the floor of the
walking torque. This sets the default pose to thigh 0.35 / shin -0.52 in isaac_lab/yertle_cfg.py
and the base_height target 0.22 -> 0.24 (same 94% of stance height as before). The residual
trot action, reference trot and every reward are relative to the default pose, so nothing else
changes. Spawn height 0.25 -> 0.27 m so the taller stance (0.254 m) does not start in the ground.
"""
import re
import sys
from pathlib import Path

root = Path.cwd()
cfg = root / "isaac_lab/yertle_cfg.py"
env = root / "isaac_lab/flat_env_cfg.py"
if not cfg.exists() or not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU sim fix 2 ---" not in e:
    sys.exit("apply_sim_fix2.py first")

c = cfg.read_text()
c = re.sub(r'"\.\*_thigh":\s*[-+]?[0-9.]+', '".*_thigh": 0.35', c, count=1)
c = re.sub(r'"\.\*_shin":\s*[-+]?[0-9.]+', '".*_shin": -0.52', c, count=1)
assert '".*_thigh": 0.35' in c and '".*_shin": -0.52' in c, "stance not patched"
c = re.sub(r"pos=\(0\.0,\s*0\.0,\s*0\.25\)", "pos=(0.0, 0.0, 0.27)", c, count=1)
cfg.write_text(c)

n = len(re.findall(r'"target_height":\s*0\.22', e))
e = re.sub(r'"target_height":\s*0\.2[0-9]*', '"target_height": 0.24', e)
assert '"target_height": 0.24' in e, "base_height target not found"
env.write_text(e)
print(f"patched: stance thigh 0.35 / shin -0.52, spawn z 0.27, base_height target 0.24 ({n} line)")
