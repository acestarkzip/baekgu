"""Does the simulated servo respond like the real one? 10 deg step on the thigh joints, legs unloaded.

Hardware reference (experiments/servo-arrival, unloaded STS3215, 10 deg step, 10-90 % rise time):
register 85 = 50 -> 0.174 s, 100 -> 0.127 s, 150 -> 0.107 s; pure delay about 0.03 s.

The simulated chain is: servo-profile setpoint (accel limit) -> Isaac Lab implicit PD -> 25 g leg.
If the sim rise time is clearly longer than hardware at the same acceleration, the servo model is
too slow (the PD lag adds to the profile) and retrains #3-#5 were trained on a too-sluggish robot.

Gravity off and the body lifted, so the legs swing freely like the bench test. Control at the physics
rate (decimation 1, 5 ms samples), delay and randomization off. Run from ~/baekgu-repo with the same
local patches as training:
    for a in 0 8.7 19.5; do $LAB/isaaclab.sh -p /tmp/g/step_response.py --headless --accel $a; done
"""
import argparse
import os
import sys

import torch

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--accel", type=float, default=19.5, help="servo-profile accel rad/s^2 (0 = off: PD only)")
parser.add_argument("--step_deg", type=float, default=10.0)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402

HW = {8.7: 0.174, 14.9: 0.127, 19.5: 0.107}


def rise_time(t, y, y0, y1):
    d = y1 - y0
    f = (y - y0) / d
    def cross(level):
        idx = (f >= level).nonzero()
        return float(t[int(idx[0])]) if len(idx) else float("nan")
    return cross(0.1), cross(0.9)


def main():
    cfg = YertleFlatEnvCfg_PLAY()
    cfg.scene.num_envs = 4
    cfg.decimation = 1
    cfg.sim.render_interval = 1
    cfg.sim.gravity = (0.0, 0.0, 0.0)
    cfg.scene.robot.init_state.pos = (0.0, 0.0, 0.8)
    act = cfg.actions.joint_pos
    for k in ("delay_steps", "delay_min_steps", "strength_range", "offset_range", "accel_range"):
        if hasattr(act, k):
            setattr(act, k, 0)
    if hasattr(act, "accel_limit"):
        act.accel_limit = args.accel
    elif args.accel > 0:
        sys.exit("this env has no servo profile (accel_limit); apply_servo_profile.py first")
    cmd = cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_standing_envs = 1.0
    env = gym.make("Isaac-Velocity-Flat-Yertle-Play-v0", cfg=cfg)
    base = env.unwrapped
    env.reset()
    term = base.action_manager.get_term("joint_pos")
    names = list(term._joint_names)
    th = [i for i, n in enumerate(names) if n.endswith("_thigh")]
    scale = float(getattr(term.cfg, "scale", 0.25)) if not isinstance(getattr(term.cfg, "scale", 0.25), dict) else 0.25
    raw_step = (args.step_deg * 3.14159265 / 180.0) / scale
    robot = base.scene["robot"]
    jth = [robot.data.joint_names.index(names[i]) for i in th]
    a = torch.zeros(base.num_envs, base.action_manager.total_action_dim, device=base.device)
    vc = base.command_manager.get_term("base_velocity")
    dt = base.step_dt
    with torch.inference_mode():
        for _ in range(int(1.0 / dt)):                    # settle at the stance
            vc.vel_command_b[:] = 0.0
            env.step(a)
        y0 = float(robot.data.joint_pos[:, jth].mean())
        a[:, th] = raw_step
        ts, ys = [], []
        for k in range(int(0.6 / dt)):
            vc.vel_command_b[:] = 0.0
            env.step(a)
            ts.append((k + 1) * dt)
            ys.append(float(robot.data.joint_pos[:, jth].mean()))
    t = torch.tensor(ts)
    y = torch.tensor(ys)
    y1 = y0 + args.step_deg * 3.14159265 / 180.0
    t10, t90 = rise_time(t, y, y0, y1)
    final = (float(y[-1]) - y0) * 180 / 3.14159265
    hw = HW.get(args.accel)
    print(f"STEP accel {args.accel} rad/s^2 (0 = off), dt {dt * 1000:.1f} ms, step {args.step_deg} deg on thighs, "
          f"gravity off", flush=True)
    print(f"RISE 10% at {t10:.3f} s, 90% at {t90:.3f} s, 10-90 {t90 - t10:.3f} s; reached {final:.1f} deg after 0.6 s; "
          f"hardware 10-90 {hw if hw else 'n/a'} s", flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
