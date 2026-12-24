"""BAEKGU servo profile from hardware (DRAFT, 2026-12-22): narrow the delay and add the servo's
acceleration and speed caps measured unloaded on the real STS3215 (experiments/servo-arrival/README.md).

Run from the repo root (~/baekgu-repo) after apply_servo_d2.py and apply_robust.py, with the
updated servo_model.py next to this script. Idempotent. Usage:
    python3 experiments/gait-c018/apply_servo_profile.py --accel 8.7    # register 85 = 50 (factory)
    python3 experiments/gait-c018/apply_servo_profile.py --accel 19.5   # register 85 = 150
Changes (all on the joint action term):
  * delay 1-2 policy steps (20-40 ms; measured pure delay ~0.03 s) instead of 0-2
  * setpoint acceleration --accel rad/s^2, x U(0.85, 1.15) per env and joint
  * setpoint speed cap 5.0 rad/s (measured 4.9-5.0 unloaded)
Torque-speed limits (stall 2.94 N·m, vmax 4.71 rad/s) are unchanged: loaded speed is unmeasured.
Which acceleration to train with is Ace's decision. New teacher training, then distill again.
"""
import argparse
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--accel", type=float, required=True, help="rad/s^2: 8.7 (reg85=50) or 19.5 (reg85=150)")
a = ap.parse_args()
root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("servo_model.py")
if "profile_step" not in src.read_text():
    sys.exit("servo_model.py next to this script is too old (no profile_step)")
(root / "isaac_lab/servo_model.py").write_text(src.read_text())
e = env.read_text()
if "# --- BAEKGU robust ---" not in e:
    sys.exit("apply_robust.py first")
marker = "        # --- BAEKGU servo profile ---"
block = f'''{marker}
        self.actions.joint_pos.delay_min_steps = 1
        self.actions.joint_pos.accel_limit = {a.accel}
        self.actions.joint_pos.accel_range = 0.15
        self.actions.joint_pos.profile_vmax = 5.0
'''
if marker in e:                                   # replace the old block (new --accel)
    start = e.index(marker)
    end = e.index("        self.actions.joint_pos.profile_vmax = 5.0\n", start) + len("        self.actions.joint_pos.profile_vmax = 5.0\n")
    e = e[:start] + block + e[end:]
else:
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + "\n" + anchor, 1)
env.write_text(e)
print(f"patched: delay 1-2 steps, setpoint accel {a.accel} rad/s^2 +-15%, setpoint speed 5.0 rad/s")
