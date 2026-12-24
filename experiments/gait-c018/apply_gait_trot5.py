"""BAEKGU trot step 5 (2026-12-21): residual policy around the reference trot.

Run from the repo root (~/baekgu-repo) after apply_gait_trot4.py. Idempotent.
Step 4 (2.3 kg): partial. Height 0.20 m reached, front legs at the standing pose,
stands still at zero command (stop trot% 31). But the body pitches nose-up 0.45 rad
with the rear legs folded, saturation 27-36%, forward only 0.17 at 0.30 command.
Steps 1-4 each moved the same exploit to another place: the policy can push joints
~0.9 rad away from the pose. This changes the action itself:
  * joint target = standing pose + reference trot offset (phase, command) + 0.25 x
    clamp(policy output, +-1), i.e. the policy only corrects the reference by at most
    0.25 rad per joint. Rewards unchanged.
Needs the updated gait_prior.py (copied again by this script). New training.
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("gait_prior.py")
if "ResidualTrotAction" not in src.read_text():
    sys.exit("use the new gait_prior.py (with ResidualTrotAction) next to this script")
(root / "isaac_lab/gait_prior.py").write_text(src.read_text())
e = env.read_text()
if "# --- BAEKGU trot step 4 ---" not in e:
    sys.exit("apply_gait_trot4.py first")
marker = "        # --- BAEKGU trot step 5 ---"
if marker not in e:
    block = f'''{marker}
        _a = self.actions.joint_pos
        self.actions.joint_pos = gp.ResidualTrotActionCfg(
            asset_name=_a.asset_name, joint_names=_a.joint_names, scale=_a.scale,
            use_default_offset=True, clip=_a.clip, raw_limit=1.0,
        )

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: residual action (pose + reference trot + 0.25 x clamp(raw, 1))")
