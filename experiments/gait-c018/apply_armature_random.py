"""Randomize joint-side rotor inertia (armature) per environment for training (retrain #8, 2026-12-24).

Policy #6 was trained at a fixed 0.018 kg*m^2 and holds only at 0.009-0.018: at 0 it falls 32-191
times, at 0.028 70-81 (servo-side knee limit, 40-60 ms delay; gait-c018 README). The real C018 value
is unmeasured, so training must cover the whole plausible range. Each environment draws one value
U(lo, hi) at start-up (Isaac Lab events.randomize_joint_parameters, all 12 leg joints, mode "startup").
eval_walk_load.py --armature turns this event off so a fixed value is evaluated.

Run from the repo root after apply_armature.py (which sets the base value). Idempotent:
    python3 experiments/gait-c018/apply_armature_random.py --lo 0.003 --hi 0.035
    python3 experiments/gait-c018/apply_armature_random.py --restore
"""
import argparse
import re
import sys
from pathlib import Path

BEGIN = "        # BAEKGU armature random begin\n"
END = "        # BAEKGU armature random end\n"
ANCHOR = "        self.events.base_com = None\n"


def patch(text, lo=None, hi=None):
    """flat_env_cfg.py text with the block removed, then (if lo is given) inserted after the first ANCHOR."""
    text = re.sub(re.escape(BEGIN) + r".*?" + re.escape(END), "", text, flags=re.S)
    if lo is None:
        return text
    if not 0 <= lo < hi:
        raise ValueError("need 0 <= lo < hi")
    i = text.find(ANCHOR)
    if i < 0:
        raise ValueError("anchor 'self.events.base_com = None' not found in flat_env_cfg.py")
    block = (BEGIN
             + "        import isaaclab.envs.mdp as _baekgu_mdp\n"
             + "        from isaaclab.managers import EventTermCfg as _BaekguEvT, SceneEntityCfg as _BaekguSEC\n"
             + "        self.events.randomize_armature = _BaekguEvT(\n"
             + "            func=_baekgu_mdp.randomize_joint_parameters, mode=\"startup\",\n"
             + "            params={\"asset_cfg\": _BaekguSEC(\"robot\", joint_names=[\".*\"]),\n"
             + f"                    \"armature_distribution_params\": ({lo}, {hi}),\n"
             + "                    \"operation\": \"abs\", \"distribution\": \"uniform\"})\n"
             + END)
    j = i + len(ANCHOR)
    return text[:j] + block + text[j:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lo", type=float, default=0.003, help="kg*m^2")
    ap.add_argument("--hi", type=float, default=0.035, help="kg*m^2")
    ap.add_argument("--restore", action="store_true")
    a = ap.parse_args()
    env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
    if not env.exists():
        sys.exit("run from the repo root")
    try:
        env.write_text(patch(env.read_text(), None if a.restore else a.lo, a.hi))
    except ValueError as e:
        sys.exit(str(e))
    print("restored (fixed armature only)" if a.restore else f"patched: armature U({a.lo}, {a.hi}) kg*m^2 per env at startup")


if __name__ == "__main__":
    main()
