r"""Drive the BAEKGU student policy in Isaac Lab (GUI) from the phone controller.

Same path as the real robot will use: phone page -> phone_server.CommandSource ->
supervisor.Supervisor (clamp, rate limit, STAND on a stale link, STOP on tilt/tracking) ->
velocity command of the policy. body_state.py runs too, with MADE-UP temperatures (sim_body.py), so slowing down,
sitting to cool and noticing a stuck joint can be tried. The safety.py servo rules are skipped (no servos here).
In simulation a STOP resets the robot after 3 s (after heat: once cooled); on hardware STOP stays latched.
Type in the terminal, then Enter:  h = heat / cool the right rear knee,  j = jam / free the right rear thigh.
Changes no file in the repo: --armature only sets the value of this run.

Run from the repo root (~/baekgu-repo), after apply_deploy_student.py:
    $LAB/isaaclab.sh -p dev/hardware/deploy/phone/sim_teleop.py --checkpoint <distill run>/model_299.pt
Open the printed URL on a phone on the same Wi-Fi.
"""
import argparse
import os
import queue
import sys
import threading
import time

import torch  # noqa: F401  (import order: before the Kit app)

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--nominal", action="store_true", help="servo-model randomization off")
parser.add_argument("--armature", type=float, default=None,
                    help="fixed rotor inertia kg*m^2 for this run (policy #6: 0.018); default: what isaac_lab/ is set to")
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
from sim_body import JAM, SimBody  # noqa: E402
from supervisor import STOP, Supervisor  # noqa: E402

JAMMED_RAD_S = 0.005        # joint speed limit that stands in for a stuck joint


def read_keys(keys):
    for line in sys.stdin:
        keys.put(line)


def hold_targets(term, body):
    """Let body.hold (sitting) replace the policy's joint targets."""
    inner = term.process_actions

    def process(actions):
        inner(actions)
        if body.hold is not None:
            term._processed_actions = torch.tensor([body.hold], device=actions.device, dtype=actions.dtype)
    term.process_actions = process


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
    if args.armature is not None:
        for actuator in cfg.scene.robot.actuators.values():
            actuator.armature = args.armature
        if getattr(cfg.events, "randomize_armature", None) is not None:
            cfg.events.randomize_armature = None
        print(f"armature: {args.armature} kg*m^2 (this run only)")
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
    names = list(robot.joint_names)
    if list(term._joint_names) != names:
        sys.exit("joint order of the action differs from the robot's")
    body, keys, jammed = SimBody(names), queue.Queue(), False
    hold_targets(term, body)
    jam_id = [names.index(JAM)]
    free_speed = float(robot.data.joint_vel_limits[0, jam_id[0]])
    threading.Thread(target=read_keys, args=(keys,), daemon=True).start()

    src = CommandSource()
    httpd, token = serve(src, args.port)
    sup = Supervisor([], joint_names=names)
    print(f"\n휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{args.port}/?k={token}\n"
          "이 터미널에 h + Enter: 오른쪽 뒤 무릎 가열/식히기, j + Enter: 오른쪽 뒤 허벅지 굳히기/풀기. 온도는 가짜 값이에요.\n", flush=True)

    obs = env.get_observations()
    with torch.inference_mode():
        while app.is_running():
            t0 = time.time()
            cmd, t_rx, stop = src.latest()
            g = robot.data.projected_gravity_b[0]
            roll, pitch = float(torch.atan2(g[1], -g[2])), float(torch.atan2(-g[0], -g[2]))
            q = robot.data.joint_pos[0].tolist()
            tgt = term.processed_actions[0].tolist()
            while not keys.empty():
                if text := body.key(keys.get()):
                    print(text, flush=True)
            if body.jam != jammed:
                jammed = body.jam
                robot.write_joint_velocity_limit_to_sim(JAMMED_RAD_S if jammed else free_speed, joint_ids=jam_id)
            now = time.monotonic()               # simulation state is read right here, so it is fresh
            care = body.update(now, base.step_dt, q, tgt, robot.data.applied_torque[0].tolist())
            state, use, why = sup.step(now=now, sensor_time=now, roll=roll, pitch=pitch, telemetry={}, q=q,
                                       target=tgt, phone_cmd=cmd, phone_time=t_rx, phone_stop=stop, phone_cut=src.cut,
                                       slow=care.slow, rest=care.rest)
            src.set_state(state, why, use)
            src.set_body(body.snapshot())
            if text := body.news():
                print(text, flush=True)
            if body.after(now, sup, state == STOP):      # simulation only: reset and continue
                print(f"STOP ({why}) -> 시뮬레이션 리셋", flush=True)
                body.restart()
                env.reset()
                obs = env.get_observations()
                sup.reset()
                src.clear_stop()
                use = [0.0, 0.0, 0.0]
            vel.vel_command_b[:] = torch.tensor(use, device=base.device)
            obs, _, _, _ = env.step(policy(obs))
            time.sleep(max(0.0, base.step_dt - (time.time() - t0)))   # real time
    httpd.shutdown()


if __name__ == "__main__":
    main()
    app.close()
