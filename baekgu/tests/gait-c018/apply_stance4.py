"""BAEKGU stance 4 (2026-12-21): train standing still more often, one change.

Run from the repo root (~/baekgu-repo) after apply_stance3.py. Idempotent.
Stance 3 (residual penalty) is the best result so far at 2.3 kg: forward RMS 130% of rated
(stance 2: 230%), saturation 2%, trot% 92-99 in every moving case, feet under the hips,
pitch 0. But with a zero command it still steps in place (trot% 64, contact 52-67%).
The trot prior already asks for all four feet down when the command is zero; the policy just
rarely sees zero commands (rel_standing_envs 0.02 in the inherited command config).
This raises rel_standing_envs to 0.2 and changes nothing else.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
if "# --- BAEKGU stance 3 ---" not in e:
    sys.exit("apply_stance3.py first")
marker = "        # --- BAEKGU stance 4 ---"
if marker not in e:
    block = f'''{marker}
        self.commands.base_velocity.rel_standing_envs = 0.2

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: rel_standing_envs 0.2")
