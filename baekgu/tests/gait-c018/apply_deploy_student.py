"""BAEKGU deployable student (2026-12-22): distill the stance 4 teacher into a policy that uses
only what the real robot can measure.

Run from the repo root (~/baekgu-repo) after apply_servo_d2.py. Idempotent.
The stance 4 policy observes the base linear velocity, which the real robot cannot measure
(one IMU, MPU9250 in the original Yertle; no foot or body velocity sensor). Yertle already has
teacher-student distillation (isaac_lab/distill.py, distill_env_cfg.py): the student sees the
policy observations minus base linear velocity, with observation noise ON (Isaac Lab default
corruption), and imitates the frozen teacher's actions.
BAEKGU's policy also observes the trot phase clock (apply_gait_trot.py), which the inherited
student group does not have. This adds it to the student group; nothing else changes.
The env keeps the servo model D2 (apply_servo_d2.py), so the student learns under servo limits.
"""
import sys
from pathlib import Path

root = Path.cwd()
p = root / "isaac_lab/distill_env_cfg.py"
env = root / "isaac_lab/flat_env_cfg.py"
if not p.exists():
    sys.exit("run from the repo root")
if "# --- BAEKGU servo model D2 ---" not in env.read_text():
    sys.exit("apply_servo_d2.py first")
s = p.read_text()
marker = "        # --- BAEKGU student phase ---"
if marker not in s:
    anchor = "        super().__post_init__()\n        # flat env removes the height scanner"
    if anchor not in s:
        sys.exit("unexpected distill_env_cfg.py (anchor not found)")
    block = f'''        super().__post_init__()
{marker}
        from isaaclab.managers import ObservationTermCfg as ObsTerm
        from . import gait_prior as gp
        self.observations.student.gait_phase = ObsTerm(func=gp.phase_obs)
        # flat env removes the height scanner'''
    s = s.replace(anchor, block, 1)
    p.write_text(s)
print("patched: student observation group gets the trot phase clock")
