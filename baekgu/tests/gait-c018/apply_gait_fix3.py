"""BAEKGU gait fix 3 (2026-12-21): make it walk again without the stall torque.

Run from the repo root (~/baekgu-repo) after fix 1 and fix 2. Idempotent.
Fix 2 result: saturation 2-8% (was ~50%), current 10-12 A (was 20-22 A),
height 0.235 m, but vx 0.00 for every command: standing still became the
best deal (alive bonus + penalties > velocity tracking).
This rebalances toward tracking:
  * track_lin_vel_xy_exp 1.5 -> 3.0, track_ang_vel_z_exp 0.75 -> 1.5
  * is_alive 1.0 -> 0.5
  * hip_deviation -0.2 -> -0.05
  (torque_over_cap -0.05 and dof_torques -0.001 stay)
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU gait fix 2 ---" not in e:
    sys.exit("apply_gait_fix2.py first")
marker = "        # --- BAEKGU gait fix 3 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.track_lin_vel_xy_exp.weight = 3.0
        self.rewards.track_ang_vel_z_exp.weight = 1.5
        self.rewards.is_alive.weight = 0.5
        self.rewards.hip_deviation.weight = -0.05

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: tracking x2, is_alive 0.5, hip_deviation -0.05")
