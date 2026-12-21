r"""Per-leg posture diagnosis of a trained policy (headless, Isaac Lab). 2026-12-21.

Why are the front legs folded? Prints, per leg, mean joint angles vs the standing pose,
foot tip position in the body frame, contact share, mean |torque|, and base pitch.
Run from the repo root:
    $LAB/isaaclab.sh -p gait_diag.py --headless --checkpoint <run>/model_1499.pt

Old header of the load script follows (options are shared):

For fixed commands (stop / forward / backward / left / right / turn) it reports fall rate,
velocity tracking, and per-joint torque and speed use against a servo's stall, rated
(continuous) torque and no-load speed, plus an estimated total servo current.

Run from the repo root:
    $LAB/isaaclab.sh -p baekgu/tests/servo-c018/eval_walk_load.py --headless \
        --checkpoint <run>/model_499.pt --stall 2.94 --rated 0.98 --vmax 4.71 --label C018

Notes
- applied_torque of an implicit actuator is the clipped PD torque Isaac Lab computes, an
  estimate of what PhysX applies. Current is estimated as |tau| / stall * stall_current.
- Simulation evidence only; heat, voltage sag and real mass distribution are not modelled.
"""

import argparse
import functools
import os
import sys

import torch  # noqa: F401  (import order: before the Kit app, as in isaac_lab/play.py)
from rsl_rl.runners import OnPolicyRunner

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--num_envs", type=int, default=64)
parser.add_argument("--zero_action", action="store_true", help="ignore the policy: send zero actions (pure standing pose / reference)")
parser.add_argument("--seconds", type=float, default=6.0, help="per command case")
parser.add_argument("--stall", type=float, default=2.94, help="N·m")
parser.add_argument("--rated", type=float, default=0.98, help="N·m, 0 = unknown")
parser.add_argument("--vmax", type=float, default=4.71, help="rad/s")
parser.add_argument("--stall_current", type=float, default=2.7, help="A per servo at stall")
parser.add_argument("--label", default="servo")
parser.add_argument("--extra_mass", type=float, default=None,
                    help="kg added to the base, fixed for every env (URDF total 2.15 kg); default keeps training randomisation")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
from isaaclab.utils.math import quat_apply  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402  (registers tasks)
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg  # noqa: E402

print = functools.partial(print, flush=True)  # noqa: A001  (Kit exits without flushing piped stdout)

CASES = [("stop", 0.0, 0.0, 0.0), ("forward", 0.3, 0.0, 0.0)]
LEGS = ["lf", "rf", "lb", "rb"]


def main():
    from isaaclab.utils.math import quat_apply_inverse, euler_xyz_from_quat
    env_cfg = YertleFlatEnvCfg_PLAY()
    env_cfg.scene.num_envs = args.num_envs
    cmd = env_cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_standing_envs = 0.0
    cmd.rel_heading_envs = 0.0
    cmd.resampling_time_range = (1.0e6, 1.0e6)
    if args.extra_mass is not None:
        env_cfg.events.add_base_mass.params["mass_distribution_params"] = (args.extra_mass, args.extra_mass)
        env_cfg.events.add_base_mass.params["operation"] = "add"
    env_cfg.episode_length_s = max(env_cfg.episode_length_s, args.seconds + 5.0)
    env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=env_cfg)
    env = RslRlVecEnvWrapper(env)
    runner = OnPolicyRunner(env, YertleFlatPPORunnerCfg().to_dict(), log_dir=None, device=env.unwrapped.device)
    runner.load(args.checkpoint)
    policy = runner.get_inference_policy(device=env.unwrapped.device)
    if args.zero_action:
        _n = env.unwrapped.action_manager.total_action_dim
        policy = lambda o: torch.zeros(o.shape[0], _n, device=o.device)  # noqa: E731
    base = env.unwrapped
    robot = base.scene["robot"]
    sensor = base.scene.sensors["contact_forces"]
    term = base.command_manager.get_term("base_velocity")
    jn = robot.data.joint_names
    bn = robot.data.body_names
    q0 = robot.data.default_joint_pos[0]
    print("\nURDF joint order:", jn)
    print("default pose:", {n: round(float(v), 3) for n, v in zip(jn, q0)})
    steps = int(args.seconds / base.step_dt)
    settle = int(1.0 / base.step_dt)
    off = torch.tensor([0.0, 0.0, -0.134], device=base.device)
    with torch.inference_mode():
        for name, vx, vy, wz in CASES:
            obs = env.get_observations()
            obs = obs[0] if isinstance(obs, tuple) else obs
            target = torch.tensor([vx, vy, wz], device=base.device)
            qs = taus = feet = cons = None
            pitch = h = 0.0
            n = 0
            for k in range(settle + steps):
                term.vel_command_b[:] = target
                obs, _, _, _ = env.step(policy(obs))
                obs = obs[0] if isinstance(obs, tuple) else obs
                if k < settle:
                    continue
                q = robot.data.joint_pos.mean(0)
                tau = robot.data.applied_torque.abs().mean(0)
                fp = []
                for leg in LEGS:
                    i = bn.index(f"{leg}_shin")
                    tip = robot.data.body_pos_w[:, i] + quat_apply(robot.data.body_quat_w[:, i], off.expand(args.num_envs, 3))
                    rel = quat_apply_inverse(robot.data.root_quat_w, tip - robot.data.root_pos_w)
                    fp.append(rel.mean(0))
                fp = torch.stack(fp)
                ids = [sensor.body_names.index(f"{leg}_shin") for leg in LEGS]
                c = (sensor.data.net_forces_w[:, ids].norm(dim=-1) > 1.0).float().mean(0)
                _, p, _ = euler_xyz_from_quat(robot.data.root_quat_w)
                p = torch.atan2(torch.sin(p), torch.cos(p))
                qs = q if qs is None else qs + q
                taus = tau if taus is None else taus + tau
                feet = fp if feet is None else feet + fp
                cons = c if cons is None else cons + c
                pitch += float(p.mean())
                h += float(robot.data.root_pos_w[:, 2].mean())
                n += 1
            qs, taus, feet, cons = qs / n, taus / n, feet / n, cons / n
            print(f"\n## {args.label} {name}: base height {h / n:.3f} m, pitch {pitch / n:+.3f} rad (+ = nose down)")
            print("leg  shoulder  thigh(dev)      shin(dev)       foot_x   foot_z   contact  |tau| sh/th/sn")
            for li, leg in enumerate(LEGS):
                js = [jn.index(f"{leg}_{p}") for p in ("shoulder", "thigh", "shin")]
                a = [float(qs[j]) for j in js]
                d = [float(qs[j] - q0[j]) for j in js]
                t = [float(taus[j]) for j in js]
                print(f"{leg:4s} {a[0]:+.2f}     {a[1]:+.2f} ({d[1]:+.2f})   {a[2]:+.2f} ({d[2]:+.2f})   "
                      f"{float(feet[li, 0]):+.3f}   {float(feet[li, 2]):+.3f}   {float(cons[li]) * 100:5.1f}%   "
                      f"{t[0]:.2f}/{t[1]:.2f}/{t[2]:.2f}")
    print("\nfoot_x/z = 발끝 위치(몸통 기준, m). 앞다리 foot_x는 +0.115 근처, 뒷다리는 -0.124 근처면 다리가 엉덩이 바로 아래.")
    env.close()
    app.close()


if __name__ == "__main__":
    main()
