"""1-minute check BEFORE a long training run: does the action term really use the stance offset?

Run from ~/baekgu-repo with the same local patches as training:
    $LAB/isaaclab.sh -p check_action_offset.py --headless
Prints the action term's offset (expect shoulder 0, thigh 0.35, shin -0.52), then holds raw action 0
with a stop command for 3 s and prints the mean thigh/knee angle (expect near +20 / -30 deg).
Prints OFFSET_OK or OFFSET_BAD. Background: experiments/gait-c018/README.md (2026-12-22 offset bug).
"""
import argparse
import math
import os
import sys

import torch

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402

EXPECT = {"_shoulder": 0.0, "_thigh": 0.35, "_shin": -0.52}


def main():
    cfg = YertleFlatEnvCfg_PLAY()
    cfg.scene.num_envs = 4
    for k in ("delay_steps", "strength_range", "offset_range"):
        if hasattr(cfg.actions.joint_pos, k):
            setattr(cfg.actions.joint_pos, k, 0)
    cmd = cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_standing_envs = 1.0
    env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=cfg)
    base = env.unwrapped
    env.reset()
    term = base.action_manager.get_term("joint_pos")
    names = list(term._joint_names)
    off = term._offset
    off = off[0].tolist() if torch.is_tensor(off) else [float(off)] * len(names)
    print("ACTION_TERM", type(term).__name__, flush=True)
    print("OFFSET", {n: round(v, 3) for n, v in zip(names, off)}, flush=True)
    ok = all(abs(v - e) < 1e-3 for n, v in zip(names, off) for k, e in EXPECT.items() if n.endswith(k))
    robot = base.scene["robot"]
    zero = torch.zeros(base.num_envs, base.action_manager.total_action_dim, device=base.device)
    with torch.inference_mode():
        for _ in range(int(3.0 / base.step_dt)):
            base.command_manager.get_term("base_velocity").vel_command_b[:] = 0.0
            env.step(zero)
    q = robot.data.joint_pos
    jn = robot.data.joint_names
    deg = lambda key: float(q[:, [i for i, n in enumerate(jn) if n.endswith(key)]].mean()) * 180 / math.pi  # noqa: E731
    print(f"POSE thigh {deg('_thigh'):+.1f} deg, knee {deg('_shin'):+.1f} deg (design +20.1 / -29.8)", flush=True)
    print("OFFSET_OK" if ok else "OFFSET_BAD", flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
