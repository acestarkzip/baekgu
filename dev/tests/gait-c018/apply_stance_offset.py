"""BAEKGU action offset fix (2026-12-22): make the action's base pose the designed stance.

Run from the repo root (~/baekgu-repo) after apply_robust.py. Idempotent.
Export parity (dev/hardware/deploy/README.md) showed the action term's offset was 0 in the
trained envs although `use_default_offset=True` and the articulation default pose is
thigh 0.35 / shin -0.52 (why it stayed 0 is unconfirmed). Isaac Lab also clips right after
offset + residual, so with offset 0 the knee target was always cut to the -0.29 clip limit:
every policy since the residual trot stood almost straight-legged (thigh 1-15 deg, knee -17 to
-19 deg) while joint_ref / posture rewards and the observation referred to 0.35 / -0.52.
This sets the offset explicitly (a dict offset is parsed by the base JointAction, so it does not
depend on use_default_offset). Rewards and everything else unchanged. New teacher, then distill.
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU robust ---" not in e:
    sys.exit("apply_robust.py first")
marker = "        # --- BAEKGU stance offset ---"
if marker not in e:
    block = f'''{marker}
        self.actions.joint_pos.use_default_offset = False
        self.actions.joint_pos.offset = {{".*_shoulder": 0.0, ".*_thigh": 0.35, ".*_shin": -0.52}}

'''
    anchor = "        # --- terminations ---"
    if anchor not in e:
        sys.exit("unexpected flat_env_cfg.py (anchor not found)")
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: action offset = stance (shoulder 0, thigh 0.35, shin -0.52)")
