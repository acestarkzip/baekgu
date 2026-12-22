#!/usr/bin/env bash
# Apply the 2026-12-21 C018 simulation settings to a LOCAL working copy (do not commit the result).
# Changes inherited files in place: isaac_lab/yertle_cfg.py, simulation/yertle.urdf, isaac_lab/flat_env_cfg.py.
# Undo with: git checkout -- isaac_lab/yertle_cfg.py simulation/yertle.urdf isaac_lab/flat_env_cfg.py
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
# 1) STS3215-C018 limits: 30 kg·cm stall = 2.94 N·m, 45 rpm = 4.71 rad/s (Isaac Lab 2.3 needs the *_sim names)
sed -i 's/effort_limit=[0-9.]*,/effort_limit_sim=2.94,/; s/velocity_limit=[0-9.]*,/velocity_limit_sim=4.71,/' isaac_lab/yertle_cfg.py
# 2) Base mass 1.5 -> 1.85 kg (+12 x (89 g - assumed 63 g) servo weight, rounded up)
#    2026-12-22: 89 g was not verifiable; nominal C018 is 55 g. Kept on purpose (conservative)
#    until CAD mass properties arrive; see gait-c018 README weight budget.
sed -i '27s/<mass value="1.5" \/>/<mass value="1.85" \/>/' simulation/yertle.urdf
# 3) Upright gait: base-height reward + stronger feet air time
python3 - <<'PY'
p = "isaac_lab/flat_env_cfg.py"; s = open(p).read()
key = "        self.rewards.dof_pos_limits.weight = -0.1          # gentle, for the joint limits\n"
add = ("        from isaaclab.managers import RewardTermCfg as RewTerm\n"
       "        import isaaclab.envs.mdp as mdp\n"
       "        self.rewards.base_height = RewTerm(func=mdp.base_height_l2, weight=-50.0, params={'target_height': 0.20})\n"
       "        self.rewards.feet_air_time.weight = 0.5\n")
if "base_height" not in s:
    assert key in s, "flat_env_cfg.py changed upstream; patch by hand"
    open(p, "w").write(s.replace(key, key + add, 1))
PY
grep -n "_sim=" isaac_lab/yertle_cfg.py; grep -n 'mass value="1.85"' simulation/yertle.urdf; grep -n "base_height" isaac_lab/flat_env_cfg.py
echo "Now re-convert the USD (simulation/usd is git-ignored) before training."
