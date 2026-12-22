"""BAEKGU stance 3 (2026-12-21): penalise the policy's residual so it keeps the designed pose.

Run from the repo root (~/baekgu-repo) after apply_stance2.py. Idempotent. One change.
Stance 2 (thigh 0.35 / shin -0.52) lowered standing current (stop I_mean 6.0 -> 4.2 A) but
forward RMS rose 210 -> 230% of rated. gait_diag shows why: in simfix, simfix2 and stance2
alike the policy pushes its residual to the +-0.25 rad cap even when standing still (front
thigh -0.24, rear thigh +0.25, rear shin -0.30), spreading the feet fore-aft (rear foot 4.6 cm
behind its hip) and bending the rear knees again, so the straighter stance is undone and
rb_shin carries 1.25 N.m standing, 1.85 N.m walking. The reference trot (stride, foot lift)
is not part of the residual, so penalising the residual leaves normal stepping free:
    action_l2 (sum of squared raw actions) weight -0.1, about -0.8 per step at the cap.
Nothing else changes.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if '"target_height": 0.24' not in e:
    sys.exit("apply_stance2.py first")
marker = "        # --- BAEKGU stance 3 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.residual_l2 = RewTerm(func=mdp.action_l2, weight=-0.1)

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: residual_l2 (action_l2) -0.1")
