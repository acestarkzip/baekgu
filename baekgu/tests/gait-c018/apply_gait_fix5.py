"""BAEKGU gait fix 5 (2026-12-21): raise the plain torque cost, one change only.

Run from the repo root (~/baekgu-repo) after fixes 1-4. Idempotent.
Fix 4 (over-cap penalty removed) walks again: fwd 0.17, back -0.19 m/s, falls 0,
but crouched (0.17 m) and knees at stall (sat 25-34%). The training log shows the
torque cost is negligible: dof_torques_l2 = -0.047 per episode vs tracking +2.72.
This sets dof_torques_l2 -0.001 -> -0.005 (about -0.2 per episode at the same
torque, still well below tracking) and changes nothing else.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU gait fix 4 ---" not in e:
    sys.exit("apply_gait_fix4.py first")
marker = "        # --- BAEKGU gait fix 5 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.dof_torques_l2.weight = -0.005

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: dof_torques_l2 -0.005")
