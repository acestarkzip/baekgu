"""BAEKGU gait prior: trot (2026-12-21).

Run from the repo root (~/baekgu-repo) after fixes 1-5. Idempotent.
Fix 5 tracks 0.30 m/s with 0 falls but looks like shuffling: crouched (0.16-0.18 m),
knee at stall 28% of the time, no clear stepping pattern. Number tuning alone was
not giving a natural gait, so this adds a reference gait (the idea used by Open Duck
Mini and most small legged robots):
  * observation: phase clock [sin, cos] of a 0.5 s trot cycle (obs 48 -> 50, so
    train a NEW policy; old checkpoints will not load into this env)
  * trot_contact     +1.0  diagonal pairs lf+rb / rf+lb alternate stance and swing;
                           all four feet down when the command is ~0
  * swing_clearance  +0.5  swing feet lifted up to 3.5 cm
  * feet_air_time threshold 0.5 -> 0.2 s (a 0.5 s trot has 0.25 s swings; the old
    threshold would punish every trot step)
Writes isaac_lab/gait_prior.py next to flat_env_cfg.py.
"""
import sys
from pathlib import Path

root = Path.cwd()
env = root / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
src = Path(__file__).with_name("gait_prior.py")
if not src.exists():
    sys.exit("gait_prior.py must be in the same folder as this script")
(root / "isaac_lab/gait_prior.py").write_text(src.read_text())

e = env.read_text()
if "# --- BAEKGU gait fix 5 ---" not in e:
    sys.exit("apply_gait_fix5.py first")
marker = "        # --- BAEKGU gait prior: trot ---"
if marker not in e:
    block = f'''{marker}
        from isaaclab.managers import ObservationTermCfg as ObsTerm
        from . import gait_prior as gp
        self.observations.policy.gait_phase = ObsTerm(func=gp.phase_obs)
        self.rewards.trot_contact = RewTerm(
            func=gp.trot_contact, weight=1.0,
            params={{"sensor_cfg": SceneEntityCfg("contact_forces", body_names=gp.FEET, preserve_order=True)}},
        )
        self.rewards.swing_clearance = RewTerm(
            func=gp.swing_clearance, weight=0.5,
            params={{"asset_cfg": SceneEntityCfg("robot", body_names=gp.FEET, preserve_order=True)}},
        )
        self.rewards.feet_air_time.params["threshold"] = 0.2

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: phase obs (0.5 s), trot_contact +1.0, swing_clearance +0.5, air-time threshold 0.2 s")
