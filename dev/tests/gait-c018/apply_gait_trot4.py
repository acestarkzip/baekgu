"""BAEKGU trot step 4 (2026-12-21): stop the long braced stance.

Run from the repo root (~/baekgu-repo) after apply_gait_trot3.py. Idempotent.
Step 3 (reference joint trajectory) changed nothing (forward height 0.157 m, sat 25.7%).
gait_diag.py showed why:
  * front feet +0.28 m ahead of the body centre (hips at +0.115), rear feet -0.25 m
    (hips at -0.124): a long fore-aft brace. Front thigh/shin sit at their clip limits.
    With knees pointing back, reaching forward looks like a folded front leg.
  * joint_ref used sigma 0.2 rad; at ~0.7 rad error exp(-err/sigma^2) ~ 0.0005, so the
    reward was flat and gave no learning signal (bug in step 3).
Changes:
  * joint_ref sigma 0.2 -> 0.5 rad (signal even when far from the reference)
  * feet_fore_aft -2.0: penalty per metre a foot tip is more than 6 cm fore/aft of its hip
Needs the updated gait_prior.py (copied again by this script).
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("gait_prior.py")
if "feet_fore_aft_excess" not in src.read_text():
    sys.exit("use the new gait_prior.py (with feet_fore_aft_excess) next to this script")
(root / "isaac_lab/gait_prior.py").write_text(src.read_text())
e = env.read_text()
if "# --- BAEKGU trot step 3 ---" not in e:
    sys.exit("apply_gait_trot3.py first")
marker = "        # --- BAEKGU trot step 4 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.joint_ref.params["sigma"] = 0.5
        self.rewards.feet_fore_aft = RewTerm(
            func=gp.feet_fore_aft_excess, weight=-2.0,
            params={{"asset_cfg": SceneEntityCfg("robot", body_names=gp.PLACE_FEET, preserve_order=True)}},
        )

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: joint_ref sigma 0.5, feet_fore_aft -2.0 (feet within 6 cm of hips, fore/aft)")
