"""BAEKGU robustness (2026-12-22): train against the reality gaps the servo model leaves out.

Run from the repo root (~/baekgu-repo) after apply_servo_d2.py, with the updated servo_model.py
next to this script. Idempotent.
The stance 4 teacher and its student were trained with exact, instant, identical servos. The
real bus has latency, servos differ unit to unit and with battery voltage, and the zero jig
leaves a calibration error. Unmeasured until the servos arrive, so the ranges are generous and
get narrowed after C1-C4 measurements:
  * target delay 0-2 policy steps (0-40 ms at 20 ms per step), per env, per episode
  * servo torque x U(0.8, 1.2) per env and joint
  * joint target offset U(-0.03, +0.03) rad (about 1.7 deg) per env and joint
Rewards and everything else unchanged. New teacher training, then distill again.
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("servo_model.py")
if "delay_steps" not in src.read_text():
    sys.exit("servo_model.py next to this script is too old (no delay_steps)")
(root / "isaac_lab/servo_model.py").write_text(src.read_text())
e = env.read_text()
if "# --- BAEKGU servo model D2 ---" not in e:
    sys.exit("apply_servo_d2.py first")
marker = "        # --- BAEKGU robust ---"
if marker not in e:
    block = f'''{marker}
        self.actions.joint_pos.delay_steps = 2
        self.actions.joint_pos.strength_range = 0.2
        self.actions.joint_pos.offset_range = 0.03

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: delay 0-2 steps, strength +-20%, target offset +-0.03 rad")
