"""BAEKGU physics fix (2026-12-21): PhysX solver iterations 4/0 -> 16/2.

Run from the repo root (~/baekgu-repo) after the gait patches. Idempotent.
Root cause of every odd posture today (fix 1 to trot step 5): with the inherited solver
settings (4 position / 0 velocity iterations, dt 5 ms) the robot cannot even stand.
stand_test.py with zero policy output, 2.175 kg:
  * 4/0 iterations:  knees collapse to -2.7 rad (past the -1.57 limit), height 0.125 m,
    knee torque pinned at 2.94 N.m. Same with a 20 N.m effort limit.
  * 16/2 iterations: height 0.234 m, level, knee torque 0.4-1.1 N.m, stable 5 s.
  * dt 1 ms:         same as 16/2 (kept 5 ms + more iterations: cheaper).
The legs are 25 g links under a 1.85 kg base (74:1); PhysX needs more iterations for that.
Every policy so far learned to brace against a model whose knees could not hold.
"""
import sys
from pathlib import Path

env = Path.cwd() / "isaac_lab/flat_env_cfg.py"
if not env.exists():
    sys.exit("run from the repo root")
e = env.read_text()
marker = "        # --- BAEKGU physics fix ---"
if marker not in e:
    block = f'''{marker}
        self.scene.robot.spawn.articulation_props.solver_position_iteration_count = 16
        self.scene.robot.spawn.articulation_props.solver_velocity_iteration_count = 2

'''
    anchor = "        # --- terminations ---"
    e = e.replace(anchor, block + anchor, 1)
    env.write_text(e)
print("patched: solver iterations 16/2")
