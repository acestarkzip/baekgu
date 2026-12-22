"""BAEKGU gait fix 2 (2026-12-21): stop the knee from pressing at stall torque.

Run from the repo root (~/baekgu-repo) AFTER apply_knee_back.py. Idempotent.
Fix 1 result: knees backward, height 0.22 m OK, falls 0, but rf_shin RMS at
stall even when standing (sat ~50%) and forward tracking only 0.18/0.30 m/s.
Torque costs were too small to matter (2.94^2 * 0.0002), so legs push against
each other at full torque. This adds:
  * is_alive +1.0          keeps per-step reward positive (earlier strong
                           torque penalties made the policy end episodes early)
  * applied_torque_limits  -0.05  penalises PD demand above the 2.94 N.m cap
  * dof_torques_l2         -0.001 (was -0.0002)
  * joint_deviation_l1 on shoulders -0.2  (no splayed, braced legs)
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU gait fix 1 ---" not in e:
    sys.exit("apply_knee_back.py first")
marker = "        # --- BAEKGU gait fix 2 ---"
if marker not in e:
    block = f'''{marker}
        from isaaclab.managers import SceneEntityCfg
        self.rewards.is_alive = RewTerm(func=mdp.is_alive, weight=1.0)
        self.rewards.torque_over_cap = RewTerm(func=mdp.applied_torque_limits, weight=-0.05)
        self.rewards.dof_torques_l2.weight = -0.001
        self.rewards.hip_deviation = RewTerm(
            func=mdp.joint_deviation_l1, weight=-0.2,
            params={{"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_shoulder"])}},
        )

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: is_alive +1, applied_torque_limits -0.05, dof_torques -0.001, hip deviation -0.2")
