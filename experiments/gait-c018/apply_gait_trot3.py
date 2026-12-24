"""BAEKGU trot step 3 (2026-12-21): follow a reference trot joint trajectory.

Run from the repo root (~/baekgu-repo) after apply_gait_trot2.py. Idempotent.
Step 2 (leg posture penalty) FAILED: height unchanged (forward 0.158 m), trot%
87 -> 72, saturation up (20-30%), front legs braced far forward. So step 2 is undone
and replaced by imitation of an explicit reference gait (the Open Duck Mini idea):
  * leg_posture removed
  * joint_ref_tracking +1.5: thigh/shin angles follow a trot reference around the
    standing pose (stance: thigh sweeps to push the foot back; swing: knee bends
    0.4 rad to lift ~2.5 cm). Stroke scales with the forward command; zero command
    = standing pose. Needs the updated gait_prior.py (copied again by this script).
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("gait_prior.py")
if "joint_ref_tracking" not in src.read_text():
    sys.exit("use the new gait_prior.py (with joint_ref_tracking) next to this script")
(root / "isaac_lab/gait_prior.py").write_text(src.read_text())
e = env.read_text()
if "# --- BAEKGU trot step 2 ---" not in e:
    sys.exit("apply_gait_trot2.py first")
marker = "        # --- BAEKGU trot step 3 ---"
if marker not in e:
    block = f'''{marker}
        self.rewards.leg_posture = None
        self.rewards.joint_ref = RewTerm(
            func=gp.joint_ref_tracking, weight=1.5,
            params={{"asset_cfg": SceneEntityCfg("robot", joint_names=gp.REF_JOINTS, preserve_order=True)}},
        )

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: leg_posture removed, joint_ref_tracking +1.5 (reference trot)")
