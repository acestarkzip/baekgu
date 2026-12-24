"""BAEKGU gait fix 4 (2026-12-21): remove the over-cap penalty that blocks stepping.

Run from the repo root (~/baekgu-repo) after fixes 1-3. Idempotent.
Fix 1 walked (0.18 m/s) with saturation ~50%. Fix 2 added four terms and vx
dropped to exactly 0; fix 3 doubled tracking and vx stayed 0. The common term
is torque_over_cap (applied_torque_limits): with Kp 25 any swing needs > 0.12
rad of tracking error, which the cap clips, so every step is penalised.
This removes torque_over_cap and keeps the gentler costs:
  dof_torques_l2 -0.001, is_alive 0.5, tracking 3.0/1.5, hip_deviation -0.05.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU gait fix 3 ---" not in e:
    sys.exit("apply_gait_fix3.py first")
marker = "        # --- BAEKGU gait fix 4 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.torque_over_cap = None

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: torque_over_cap removed")
