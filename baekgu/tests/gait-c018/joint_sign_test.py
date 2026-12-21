"""Hang the robot from a fixed base and check every joint drive (2026-12-21).

Run from the repo root:  $LAB/isaaclab.sh -p joint_sign_test.py --headless
Why: in stand_test the knees collapse even with a 20 N.m effort limit, which no static load on a
2.2 kg robot explains. With the base fixed in the air (legs carry no weight):
  1) hold the default pose 1 s: each joint should stay within ~0.02 rad with tiny torque;
  2) step each joint group +0.3 rad: each joint should move about +0.3 rad toward the target.
A joint that runs away from its target (or to a limit at full torque) has a drive/sign problem.
"""
import argparse
import functools
import os
import sys

import torch

from isaaclab.app import AppLauncher

print = functools.partial(print, flush=True)  # noqa: A001
parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402

cfg = YertleFlatEnvCfg_PLAY()
cfg.scene.num_envs = 1
cfg.events.add_base_mass = None
cfg.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
cfg.scene.robot.spawn.articulation_props.fix_root_link = True
cfg.scene.robot.init_state.pos = (0.0, 0.0, 0.6)
cfg.terminations.base_contact = None
env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=cfg)
base = env.unwrapped
robot = base.scene["robot"]
env.reset()
jn = robot.data.joint_names
q0 = robot.data.default_joint_pos.clone()
lim = robot.data.joint_pos_limits[0]
print("limits (rad):", {n: (round(float(lim[i, 0]), 2), round(float(lim[i, 1]), 2)) for i, n in enumerate(jn)})


def run(target, steps=200):
    for _ in range(steps):
        robot.set_joint_position_target(target)
        robot.write_data_to_sim()
        base.sim.step(render=False)
        robot.update(base.physics_dt)
    return robot.data.joint_pos[0] - q0[0], robot.data.applied_torque[0]


def show(title, dq, tau):
    print(f"\n## {title}")
    for leg in ("lf", "rf", "lb", "rb"):
        print("  " + "  ".join(f"{leg}_{j}: dq {float(dq[jn.index(f'{leg}_{j}')]):+.3f} tau {float(tau[jn.index(f'{leg}_{j}')]):+.2f}"
                               for j in ("shoulder", "thigh", "shin")))


with torch.inference_mode():
    robot.write_joint_state_to_sim(q0, torch.zeros_like(q0))
    show("hold default pose 1 s (should be ~0)", *run(q0))
    for group in ("shoulder", "thigh", "shin"):
        t = q0.clone()
        for i, n in enumerate(jn):
            if n.endswith(group):
                t[:, i] += 0.3
        robot.write_joint_state_to_sim(q0, torch.zeros_like(q0))
        show(f"{group} target +0.3 rad for 1 s (that group should read ~+0.3)", *run(t))
env.close()
app.close()
