"""BAEKGU gait fix 1 (2026-12-21): knees point backward + action clip.

Run from the repo root (~/baekgu-repo). Idempotent; backups go to *.bak_kneefwd.
Why:
  * Upstream Yertle stance (thigh -0.6, shin +0.9) puts every knee in FRONT of
    the hip (+x). Forward command (+x) then looks like a Go2 walking backward.
    Mirroring the thigh/shin limits and stance puts the knees behind the hips
    while +x stays the front.
  * Policy joint targets were not clipped, so targets past the joint limits
    pinned the knee at stall torque (sat 22-37%). Targets are now clipped to the
    soft joint limits.
  * base_height target 0.22 m (stance height ~0.235 m), weight -100.
"""
import re, shutil, sys
from pathlib import Path

root = Path.cwd()
urdf = root / "simulation/yertle.urdf"
cfg = root / "isaac_lab/yertle_cfg.py"
env = root / "isaac_lab/flat_env_cfg.py"
for p in (urdf, cfg, env):
    if not p.exists():
        sys.exit(f"not found: {p} (run from the repo root)")
    b = p.with_name(p.name + ".bak_kneefwd")
    if not b.exists():
        shutil.copy(p, b)

# 1) URDF: mirror thigh and shin limits on all four legs
u = urdf.read_text()
u = u.replace('lower="-1.5708" upper="0.3491"', 'lower="-0.3491" upper="1.5708"')
u = u.replace('lower="0.2269" upper="1.5708"', 'lower="-1.5708" upper="-0.2269"')
urdf.write_text(u)
assert u.count('lower="-0.3491" upper="1.5708"') == 4 and u.count('lower="-1.5708" upper="-0.2269"') == 4, "URDF limits not as expected"

# 2) stance: thigh +0.6, shin -0.9
c = cfg.read_text()
c = re.sub(r'"\.\*_thigh":\s*-?0\.6', '".*_thigh": 0.6', c)
c = re.sub(r'"\.\*_shin":\s*-?0\.9', '".*_shin": -0.9', c)
cfg.write_text(c)
assert '".*_thigh": 0.6' in c and '".*_shin": -0.9' in c, "stance not patched"
if "effort_limit_sim" not in c:
    print("WARNING: yertle_cfg.py has no effort_limit_sim (C018 limits not applied?)")

# 3) env: action clip + base height
e = env.read_text()
marker = "        # --- BAEKGU gait fix 1 ---"
if marker not in e:
    block = f'''
{marker}
        from isaaclab.managers import RewardTermCfg as RewTerm
        import isaaclab.envs.mdp as mdp
        # clip joint targets to the soft joint limits (factor 0.9)
        self.actions.joint_pos.clip = {{
            ".*_shoulder": (-0.707, 0.707),
            ".*_thigh": (-0.253, 1.475),
            ".*_shin": (-1.504, -0.294),
        }}
        self.rewards.base_height = RewTerm(func=mdp.base_height_l2, weight=-100.0, params={{"target_height": 0.22}})
        self.rewards.feet_air_time.weight = 0.5
'''
    anchor = "        # --- terminations ---"
    assert anchor in e, "anchor not found in flat_env_cfg.py"
    # drop older base_height / feet_air_time patch lines if present
    e = "\n".join(l for l in e.splitlines() if "self.rewards.base_height = " not in l) + "\n"
    e = e.replace(anchor, block.lstrip("\n") + "\n" + anchor, 1)
    env.write_text(e)
print("patched: URDF limits, stance (thigh 0.6 / shin -0.9), action clip, base_height 0.22")
print("next: regenerate USD (convert_urdf.py), then train")
