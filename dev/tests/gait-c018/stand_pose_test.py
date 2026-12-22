"""Compare standing torque for straighter-knee stances, no training (2026-12-21).

Run from the repo root after apply_sim_fix.py:
    $LAB/isaaclab.sh -p stand_pose_test.py --headless
Why: on fixed physics the trot policy walks but knee RMS is ~2x rated, and trot loads two legs
at a time, so the standing knee torque of the default pose sets the floor. Static lever arms
(thigh 0.130 m, shin 0.134 m): the current stance (thigh 0.6, shin -0.9) puts the foot 4.0 cm
from the knee. Each candidate below puts the foot halfway between hip and knee in x, so the
knee and thigh levers are equal and shorter. Every pose runs in its own group of envs in one
launch with zero policy output, nominal mass and no resets; torques are read after 5 s.
"""
import argparse
import functools
import os
import sys

import torch

from isaaclab.app import AppLauncher

print = functools.partial(print, flush=True)  # noqa: A001
POSES = [(0.60, -0.90), (0.50, -0.73), (0.45, -0.66), (0.35, -0.52), (0.25, -0.37)]
parser = argparse.ArgumentParser()
parser.add_argument("--per_pose", type=int, default=8)
parser.add_argument("--spawn_z", type=float, default=0.30)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402

n = args.per_pose * len(POSES)
cfg = YertleFlatEnvCfg_PLAY()
cfg.scene.num_envs = n
cfg.events.add_base_mass = None
cfg.terminations.base_contact = None
cfg.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
cfg.scene.robot.init_state.pos = (0.0, 0.0, args.spawn_z)
c = cfg.commands.base_velocity
c.heading_command = False
c.rel_standing_envs = 1.0
c.ranges.lin_vel_x = c.ranges.lin_vel_y = c.ranges.ang_vel_z = (0.0, 0.0)
ap = cfg.scene.robot.spawn.articulation_props
print(f"solver iters {ap.solver_position_iteration_count}/{ap.solver_velocity_iteration_count}, dt {cfg.sim.dt}")
if ap.solver_position_iteration_count < 16:
    print("WARNING: apply_sim_fix.py not applied; knees will collapse")
env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=cfg)
base = env.unwrapped
robot = base.scene["robot"]
jn = robot.data.joint_names
group = torch.arange(n, device=base.device) // args.per_pose
dq = robot.data.default_joint_pos
for g, (th, sn) in enumerate(POSES):
    m = group == g
    for j, name in enumerate(jn):
        if name.endswith("_thigh"):
            dq[m, j] = th
        elif name.endswith("_shin"):
            dq[m, j] = sn
term = base.action_manager.get_term("joint_pos")
term._offset = dq[:, term._joint_ids].clone()
env.reset()
zero = torch.zeros(n, base.action_manager.total_action_dim, device=base.device)
with torch.inference_mode():
    for _ in range(250):
        base.step(zero)
    q = robot.data.joint_pos
    tau = robot.data.applied_torque.abs()
    h = robot.data.root_pos_w[:, 2]
    gx = robot.data.projected_gravity_b[:, 0]
    idx = {k: [jn.index(f"{leg}_{k}") for leg in legs] for k, legs in
           (("thigh", ("lf", "rf", "lb", "rb")), ("shin", ("lf", "rf", "lb", "rb")))}
    print("\n# stand_pose: zero action, 5 s, mean over envs; rated 0.98 N.m, stall 2.94 N.m")
    print("pose (thigh, shin)   height  grav_x  shin_err  |tau| thigh F/R   |tau| shin F/R   max/rated")
    for g, (th, sn) in enumerate(POSES):
        m = group == g
        tq = tau[m].mean(0)
        th_f = float(tq[idx["thigh"][:2]].mean()); th_r = float(tq[idx["thigh"][2:]].mean())
        sn_f = float(tq[idx["shin"][:2]].mean()); sn_r = float(tq[idx["shin"][2:]].mean())
        err = float((q[m][:, idx["shin"]] - sn).abs().mean())
        mx = max(th_f, th_r, sn_f, sn_r)
        print(f"({th:+.2f}, {sn:+.2f})       {float(h[m].mean()):.3f}   {float(gx[m].mean()):+.2f}    {err:.2f}      "
              f"{th_f:.2f} / {th_r:.2f}      {sn_f:.2f} / {sn_r:.2f}      {mx / 0.98 * 100:.0f}%")
env.close()
app.close()
