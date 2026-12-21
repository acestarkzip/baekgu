"""Stand still in Isaac with zero policy output and watch the knees (2026-12-21).

Run from the repo root:
    $LAB/isaaclab.sh -p stand_test.py --headless                 # C018 limits as configured
    $LAB/isaaclab.sh -p stand_test.py --headless --effort 20     # same, stronger actuators
Why: with zero actions all knees collapse to -2.0 rad at ~2.9 N.m, while the same URDF stands in
PyBullet with knee torque 0.1-0.3 N.m. A time series shows whether the knees buckle on landing
(transient) or are really loaded; a larger effort limit shows the steady torque the pose needs.
"""
import argparse
import functools
import os
import sys

import torch  # noqa: F401

from isaaclab.app import AppLauncher

print = functools.partial(print, flush=True)  # noqa: A001
parser = argparse.ArgumentParser()
parser.add_argument("--effort", type=float, default=None, help="override effort_limit_sim (N.m)")
parser.add_argument("--kp", type=float, default=None, help="override stiffness (N.m/rad)")
parser.add_argument("--spawn_z", type=float, default=None, help="override spawn height (m)")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--iters", type=int, nargs=2, default=None, help="solver position/velocity iterations")
parser.add_argument("--dt", type=float, default=None, help="physics dt (s); decimation keeps 0.02 s control")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402

cfg = YertleFlatEnvCfg_PLAY()
cfg.scene.num_envs = args.num_envs
cfg.events.add_base_mass = None            # nominal mass
cfg.terminations.base_contact = None      # watch the whole 5 s, no resets
cfg.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
c = cfg.commands.base_velocity
c.heading_command = False
c.rel_standing_envs = 1.0
c.ranges.lin_vel_x = c.ranges.lin_vel_y = c.ranges.ang_vel_z = (0.0, 0.0)
act = cfg.scene.robot.actuators["legs"]
if args.effort is not None:
    act.effort_limit_sim = args.effort
if args.kp is not None:
    act.stiffness = args.kp
if args.spawn_z is not None:
    cfg.scene.robot.init_state.pos = (0.0, 0.0, args.spawn_z)
if args.iters is not None:
    ap = cfg.scene.robot.spawn.articulation_props
    ap.solver_position_iteration_count, ap.solver_velocity_iteration_count = args.iters
if args.dt is not None:
    cfg.sim.dt = args.dt
    cfg.decimation = int(round(0.02 / args.dt))
    cfg.sim.render_interval = cfg.decimation
ap = cfg.scene.robot.spawn.articulation_props
print(f"solver iters {ap.solver_position_iteration_count}/{ap.solver_velocity_iteration_count}, dt {cfg.sim.dt}, decimation {cfg.decimation}")
print(f"actuator: stiffness {act.stiffness} damping {act.damping} effort {act.effort_limit_sim} vel {act.velocity_limit_sim}; "
      f"spawn {cfg.scene.robot.init_state.pos}")
env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=cfg)
base = env.unwrapped
robot = base.scene["robot"]
env.reset()
jn = robot.data.joint_names
mass = float(robot.root_physx_view.get_masses()[0].sum())
print(f"total mass {mass:.3f} kg; bodies {robot.data.body_names}")
zero = torch.zeros(args.num_envs, base.action_manager.total_action_dim, device=base.device)
marks = {5: "0.1s", 25: "0.5s", 50: "1s", 100: "2s", 250: "5s"}
with torch.inference_mode():
    for k in range(1, 251):
        base.step(zero)
        if k in marks:
            q = robot.data.joint_pos.mean(0)
            tau = robot.data.applied_torque.abs().mean(0)
            h = float(robot.data.root_pos_w[:, 2].mean())
            g = robot.data.projected_gravity_b.mean(0)
            s = "  ".join(f"{leg}: th {float(q[jn.index(leg + '_thigh')]):+.2f} sn {float(q[jn.index(leg + '_shin')]):+.2f} "
                          f"tau {float(tau[jn.index(leg + '_shin')]):.2f}" for leg in ("lf", "rf", "lb", "rb"))
            print(f"t={marks[k]:4s} h {h:.3f} grav_x {float(g[0]):+.2f} | {s}")
env.close()
app.close()
