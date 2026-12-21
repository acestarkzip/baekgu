r"""Measure joint load of a trained Yertle policy while walking (headless, Isaac Lab).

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
import os
import sys

import torch  # noqa: F401  (import order: before the Kit app, as in isaac_lab/play.py)
from rsl_rl.runners import OnPolicyRunner

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--num_envs", type=int, default=64)
parser.add_argument("--seconds", type=float, default=10.0, help="per command case")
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

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402  (registers tasks)
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg  # noqa: E402

CASES = [  # name, vx, vy, yaw rate
    ("stop", 0.0, 0.0, 0.0),
    ("forward", 0.3, 0.0, 0.0),
    ("backward", -0.2, 0.0, 0.0),
    ("left", 0.0, 0.15, 0.0),
    ("right", 0.0, -0.15, 0.0),
    ("turn", 0.0, 0.0, 0.8),
]


def main():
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

    base = env.unwrapped
    robot = base.scene["robot"]
    term = base.command_manager.get_term("base_velocity")
    names = robot.data.joint_names
    sensor = base.scene.sensors["contact_forces"]
    feet = [sensor.body_names.index(b) for b in ("lf_shin", "rb_shin", "rf_shin", "lb_shin")]
    steps = int(args.seconds / base.step_dt)
    settle = int(1.0 / base.step_dt)

    print(f"\n# {args.label}: stall {args.stall} N·m, rated {args.rated or '?'} N·m, vmax {args.vmax} rad/s, "
          f"{args.num_envs} envs x {args.seconds:.0f} s per case")
    print("case      falls  vx_cmd vx_meas  height  tauRMSmax  RMS/rated  tauPeak  sat%   vel@lim%  I_mean  I_p95  trot%  worst joint")
    summary = []
    with torch.inference_mode():
        for name, vx, vy, wz in CASES:
            obs = env.get_observations()
            obs = obs[0] if isinstance(obs, tuple) else obs
            target = torch.tensor([vx, vy, wz], device=base.device)
            falls = 0
            tau_sq = torch.zeros(len(names), device=base.device)
            n = 0
            peak = 0.0
            sat = vel_lim = 0.0
            vx_meas, heights, currents = [], [], []
            trot = 0.0
            for k in range(settle + steps):
                term.vel_command_b[:] = target
                obs, _, dones, extras = env.step(policy(obs))
                obs = obs[0] if isinstance(obs, tuple) else obs
                if k < settle:
                    continue
                timeouts = extras.get("time_outs", torch.zeros_like(dones))
                falls += int((dones.bool() & ~timeouts.bool()).sum())
                tau = robot.data.applied_torque.abs()
                vel = robot.data.joint_vel.abs()
                tau_sq += (tau ** 2).mean(dim=0)
                n += 1
                peak = max(peak, float(tau.max()))
                sat += float((tau >= 0.98 * args.stall).float().mean())
                vel_lim += float((vel >= 0.95 * args.vmax).float().mean())
                vx_meas.append(float(robot.data.root_lin_vel_b[:, 0].mean()))
                heights.append(float(robot.data.root_pos_w[:, 2].mean()))
                currents.append((tau / args.stall * args.stall_current).sum(dim=1))
                c = sensor.data.net_forces_w[:, feet, :].norm(dim=-1) > 1.0  # lf rb rf lb
                diag = (c[:, 0] & c[:, 1] & ~c[:, 2] & ~c[:, 3]) | (~c[:, 0] & ~c[:, 1] & c[:, 2] & c[:, 3])
                trot += float(diag.float().mean())
            rms = (tau_sq / n).sqrt()
            j = int(rms.argmax())
            cur = torch.cat(currents)
            ratio = f"{float(rms[j]) / args.rated * 100:7.0f}%" if args.rated > 0 else "      ?"
            row = (f"{name:9s} {falls:5d}  {vx:+.2f}   {sum(vx_meas) / n:+.2f}   {sum(heights) / n:.3f}   "
                   f"{float(rms[j]):6.2f}     {ratio}   {peak:5.2f}  {sat / n * 100:5.1f}   {vel_lim / n * 100:6.1f}   "
                   f"{float(cur.mean()):5.1f}  {float(cur.quantile(0.95)):5.1f}  {trot / n * 100:5.1f}  {names[j]}")
            print(row, flush=True)
            summary.append(row)
    print("\nfalls = 넘어진 env 수(전체 envs 중). RMS/rated 100% 이상 = 연속 보행 시 과열 위험. "
          "vel@lim% = 관절 속도가 무부하 속도의 95% 이상인 비율(높으면 속도 부족). I = 서보 12개 합계 추정 전류(A). "
          "trot% = 대각선 두 발(lf+rb 또는 rf+lb)만 땅에 닿아 있는 시간 비율(걷는 중 높을수록 트롯에 가까움).")
    env.close()
    app.close()


if __name__ == "__main__":
    main()
