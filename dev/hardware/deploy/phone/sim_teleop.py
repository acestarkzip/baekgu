r"""Drive the BAEKGU student policy in Isaac Lab (GUI) from the phone controller.

Same path as the real robot will use: phone page -> phone_server.CommandSource ->
supervisor.Supervisor (clamp, rate limit, STAND on a stale link, STOP on tilt/tracking) ->
velocity command of the policy. Servo telemetry rules are skipped (no servos in simulation).
In simulation a STOP resets the robot after 3 s; on hardware STOP stays latched.

Run from the repo root (~/baekgu-repo), after apply_deploy_student.py:
    $LAB/isaaclab.sh -p dev/hardware/deploy/phone/sim_teleop.py --checkpoint <distill run>/model_299.pt
Open the printed URL on a phone on the same Wi-Fi.
"""
import argparse
import os
import sys
import time

import torch  # noqa: F401  (import order: before the Kit app)

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--nominal", action="store_true", help="servo-model randomization off")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import DistillationRunner  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.getcwd(), HERE, os.path.dirname(HERE)]
import isaac_lab  # noqa: F401,E402
from isaac_lab.distill_env_cfg import YertleFlatDistillEnvCfg  # noqa: E402
from isaac_lab.rsl_rl_distill_cfg import YertleFlatDistillationRunnerCfg  # noqa: E402
from phone_server import CommandSource, lan_ip, serve  # noqa: E402
from supervisor import STOP, Supervisor  # noqa: E402


def main():
    cfg = YertleFlatDistillEnvCfg()
    cfg.scene.num_envs = 1
    cfg.episode_length_s = 1.0e5
    if args.nominal:
        for k in ("delay_steps", "strength_range", "offset_range"):
            if hasattr(cfg.actions.joint_pos, k):
                setattr(cfg.actions.joint_pos, k, 0)
    c = cfg.commands.base_velocity
    c.heading_command, c.rel_standing_envs, c.rel_heading_envs = False, 0.0, 0.0
    c.resampling_time_range = (1e6, 1e6)
    cfg.events.base_external_force_torque = None
    cfg.viewer.origin_type = "asset_root"
    cfg.viewer.asset_name = "robot"
    cfg.viewer.env_index = 0
    cfg.viewer.eye = (0.9, 0.9, 0.5)
    cfg.viewer.lookat = (0.0, 0.0, 0.1)
    env = RslRlVecEnvWrapper(gym.make("Isaac-Velocity-Flat-Yertle-Distill-v0", cfg=cfg))
    base = env.unwrapped
    runner = DistillationRunner(env, YertleFlatDistillationRunnerCfg().to_dict(), log_dir=None, device=base.device)
    runner.load(args.checkpoint)
    policy = runner.get_inference_policy(device=base.device)
    robot = base.scene["robot"]
    term = base.action_manager.get_term("joint_pos")
    vel = base.command_manager.get_term("base_velocity")

    src = CommandSource()
    httpd, token = serve(src, args.port)
    sup = Supervisor([])
    print(f"\n휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{args.port}/?k={token}\n", flush=True)

    obs = env.get_observations()
    stop_at = None
    with torch.inference_mode():
        while app.is_running():
            t0 = time.time()
            cmd, t_rx, stop = src.latest()
            g = robot.data.projected_gravity_b[0]
            roll, pitch = float(torch.atan2(g[1], -g[2])), float(torch.atan2(-g[0], -g[2]))
            q = robot.data.joint_pos[0].tolist()
            tgt = term.processed_actions[0].tolist()
            now = time.monotonic()               # simulation state is read right here, so it is fresh
            state, use, why = sup.step(now=now, sensor_time=now, roll=roll, pitch=pitch, telemetry={}, q=q,
                                       target=tgt, phone_cmd=cmd, phone_time=t_rx, phone_stop=stop)
            src.set_state(state, why, use)
            if state == STOP:
                stop_at = stop_at or time.time()
                if time.time() - stop_at > 3.0:      # simulation only: reset and continue
                    print(f"STOP ({why}) -> 시뮬레이션 리셋", flush=True)
                    env.reset()
                    obs = env.get_observations()
                    sup.reset()
                    src.clear_stop()
                    stop_at = None
                use = [0.0, 0.0, 0.0]
            vel.vel_command_b[:] = torch.tensor(use, device=base.device)
            obs, _, _, _ = env.step(policy(obs))
            time.sleep(max(0.0, base.step_dt - (time.time() - t0)))   # real time
    httpd.shutdown()


if __name__ == "__main__":
    main()
    app.close()
