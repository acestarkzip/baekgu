"""BAEKGU trot step 2 (2026-12-21): keep the legs near the standing pose, one change only.

Run from the repo root (~/baekgu-repo) after apply_gait_trot.py. Idempotent.
Trot step 1 (2.3 kg): trot% 85-97 (diagonal stepping learned), falls 0, but height
0.157 m (target 0.22), front legs folded under the body, forward 0.23 at 0.30 command,
sat 25%. The height cost (-100 * 0.06^2 = -0.36) is cheap next to the trot reward, so
the policy crouches for stability. This adds:
  * leg_posture  joint_deviation_l1 on thighs and shins, -0.2
    (distance from the standing pose thigh 0.6 / shin -0.9, about 0.22 m height)
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU gait prior: trot ---" not in e:
    sys.exit("apply_gait_trot.py first")
marker = "        # --- BAEKGU trot step 2 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.leg_posture = RewTerm(
            func=mdp.joint_deviation_l1, weight=-0.2,
            params={{"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_thigh", ".*_shin"])}},
        )

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: leg_posture joint_deviation_l1 (thigh, shin) -0.2")
