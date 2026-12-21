"""BAEKGU servo model D2 (2026-12-21): train against servo-side limits through the D2 linkage.

Run from the repo root (~/baekgu-repo) after apply_stance4.py, with servo_model.py and
linkage_D2.csv next to this script. Idempotent.
Stance 4 converted to servo side (D2 linkage, 2.3 kg): thigh and knee servo RMS 138-143% of
rated while moving, knee servo near no-load speed 9% of the time, and joint speeds well above
4.71 rad/s were recorded: the policy uses torque and speed a real servo cannot give.
This changes the servo model, rewards otherwise unchanged:
  * per-step joint effort limits from the C018 torque-speed curve through the D2 linkage
    (servo_model.ServoLimitedTrotAction, replaces the residual trot action, same targets)
  * the torque cost is computed on the servo side: dof_torques_l2 (-0.02, joint side)
    -> servo_torques_l2 (-0.02, servo side)
Copies servo_model.py and linkage_D2.csv into isaac_lab/. New training.
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
here = Path(__file__).parent
for name in ("servo_model.py", "linkage_D2.csv"):
    if not (here / name).exists():
        sys.exit(f"{name} must be next to this script")
    (root / "isaac_lab" / name).write_text((here / name).read_text())
e = env.read_text()
if "# --- BAEKGU stance 4 ---" not in e:
    sys.exit("apply_stance4.py first")
marker = "        # --- BAEKGU servo model D2 ---"
if marker not in e:
    block = f'''{marker}
        from . import servo_model as sm
        _a = self.actions.joint_pos
        self.actions.joint_pos = sm.ServoLimitedTrotActionCfg(
            asset_name=_a.asset_name, joint_names=_a.joint_names, scale=_a.scale,
            use_default_offset=True, clip=_a.clip, raw_limit=_a.raw_limit, linkage_csv=sm.DEFAULT_CSV,
        )
        self.rewards.dof_torques_l2 = None
        self.rewards.servo_torques_l2 = RewTerm(func=sm.servo_torques_l2, weight=-0.02,
                                                params={{"csv": sm.DEFAULT_CSV}})

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: servo model D2 (torque-speed limits through linkage, servo-side torque cost)")
