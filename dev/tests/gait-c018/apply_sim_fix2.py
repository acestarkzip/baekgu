"""BAEKGU sim fix 2 (2026-12-21): raise the torque cost on fixed physics, one change only.

Run from the repo root (~/baekgu-repo) after apply_sim_fix.py. Idempotent.
First retrain on fixed physics (trot step 5 stack + solver 16/2), 2.3 kg: falls 0,
forward 0.30 m/s tracked, trot% 83, front legs extended, level stand at stop.
Torque RMS is still 154-227% of rated (0.98 N.m) and the stand is crouched with the
feet spread fore-aft (knee 0.8-1.2 N.m vs 0.4-1.1 for the plain default pose).
Earlier torque-cost tuning ran on broken physics, so it is retried here:
dof_torques_l2 -0.005 -> -0.02. Nothing else changes.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU physics fix ---" not in e:
    sys.exit("apply_sim_fix.py first")
marker = "        # --- BAEKGU sim fix 2 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.dof_torques_l2.weight = -0.02

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: dof_torques_l2 -0.02")
