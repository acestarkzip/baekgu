r"""Export the BAEKGU student policy for the real robot (runs on the Isaac Lab machine).

Writes <out>/policy.npz (MLP weights) + <out>/policy.json (observation layout, joint order,
default pose, action scale, clip, trot clock) + <out>/parity.npz (sim inputs, the student
observation, the raw action and the joint targets, recorded step by step).
policy_runtime.py rebuilds the observation and the targets from the same inputs with numpy only;
`python3 dry_run.py parity --policy <out>` checks both match the simulator.

Run from the repo root (~/baekgu-repo), after apply_deploy_student.py:
    $LAB/isaaclab.sh -p dev/hardware/deploy/export_policy.py --headless \
        --checkpoint isaac_lab/runs/yertle_flat_distill/<run>/model_299.pt --out /tmp/baekgu_policy
Parity uses the nominal servo model and no observation noise, so the observation is an exact
function of the recorded state.
"""
import argparse
import json
import os
import sys

import torch  # noqa: F401  (import order: before the Kit app)

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--out", required=True)
parser.add_argument("--steps", type=int, default=150, help="parity steps per command case")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import DistillationRunner  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402
from isaac_lab import gait_prior as gp  # noqa: E402
from isaac_lab.distill_env_cfg import YertleFlatDistillEnvCfg  # noqa: E402
from isaac_lab.rsl_rl_distill_cfg import YertleFlatDistillationRunnerCfg  # noqa: E402

CASES = [(0.0, 0.0, 0.0), (0.3, 0.0, 0.0), (-0.2, 0.0, 0.0), (0.0, 0.15, 0.0), (0.0, 0.0, 0.8)]


def main():
    cfg = YertleFlatDistillEnvCfg()
    cfg.scene.num_envs = 1
    cfg.observations.student.enable_corruption = False
    for k in ("delay_steps", "strength_range", "offset_range"):
        if hasattr(cfg.actions.joint_pos, k):
            setattr(cfg.actions.joint_pos, k, 0)
    c = cfg.commands.base_velocity
    c.heading_command, c.rel_standing_envs, c.rel_heading_envs = False, 0.0, 0.0
    c.resampling_time_range = (1e6, 1e6)
    cfg.episode_length_s = 60.0
    env = RslRlVecEnvWrapper(gym.make("Isaac-Velocity-Flat-Yertle-Distill-v0", cfg=cfg))
    base = env.unwrapped
    dev = base.device
    runner = DistillationRunner(env, YertleFlatDistillationRunnerCfg().to_dict(), log_dir=None, device=dev)
    runner.load(args.checkpoint)
    policy = runner.get_inference_policy(device=dev)
    pol = runner.alg.policy

    # --- weights ---
    lin = [m for m in pol.student.modules() if isinstance(m, torch.nn.Linear)]
    acts = {type(m).__name__ for m in pol.student.modules() if not isinstance(m, (torch.nn.Linear, torch.nn.Sequential))}
    if acts - {"ELU"} and acts:
        sys.exit(f"unexpected activations {acts}")
    n_in = lin[0].weight.shape[1]
    n_obs = sum(int(np.prod(d)) for d in base.observation_manager.group_obs_term_dim["student"])
    if n_in != n_obs:
        sys.exit(f"student network takes {n_in} inputs but the student observation group has {n_obs}: "
                 "the checkpoint was not trained on the deployable observations (see rsl_rl_distill_cfg.py obs_groups)")
    w = {f"W{i}": l.weight.detach().cpu().numpy() for i, l in enumerate(lin)}
    w.update({f"b{i}": l.bias.detach().cpu().numpy() for i, l in enumerate(lin)})
    norm = getattr(pol, "student_obs_normalizer", None)
    if norm is not None and hasattr(norm, "mean"):
        w["obs_mean"] = norm.mean.detach().cpu().numpy().reshape(-1)
        w["obs_std"] = norm.std.detach().cpu().numpy().reshape(-1)
    os.makedirs(args.out, exist_ok=True)
    np.savez(os.path.join(args.out, "policy.npz"), **w)

    # --- metadata ---
    om = base.observation_manager
    names = om.active_terms["student"]
    dims = [int(np.prod(d)) for d in om.group_obs_term_dim["student"]]
    tcfgs = om._group_obs_term_cfgs["student"]
    term = base.action_manager.get_term("joint_pos")
    robot = base.scene["robot"]
    jids = term._joint_ids if not isinstance(term._joint_ids, slice) else list(range(robot.num_joints))
    clip = term._clip[0].cpu().numpy().tolist() if term.cfg.clip is not None else None
    meta = {
        "checkpoint": os.path.relpath(args.checkpoint),
        "step_dt": float(base.step_dt),
        "obs_terms": [{"name": n, "dim": d,
                       "scale": None if t.scale is None else (t.scale if isinstance(t.scale, float) else list(t.scale)),
                       "clip": None if t.clip is None else list(t.clip)} for n, d, t in zip(names, dims, tcfgs)],
        "obs_joint_names": list(robot.data.joint_names),
        "action_joint_names": list(term._joint_names),
        # the action term's own offset (can differ from the articulation default pose that the
        # joint_pos observation is relative to; 2026-12-22 parity found a 0.35 rad thigh gap)
        "default_joint_pos": (term._offset[0].cpu().numpy().tolist() if torch.is_tensor(term._offset)
                              else [float(term._offset)] * len(term._joint_names)),
        "obs_default_joint_pos": robot.data.default_joint_pos[0].cpu().numpy().tolist(),
        "action_scale": float(term.cfg.scale),
        "articulation_default_joint_pos": robot.data.default_joint_pos[0, jids].cpu().numpy().tolist(),
        "raw_limit": float(term.cfg.raw_limit),
        "clip": clip,
        "trot": {"period": float(term.cfg.period), "thigh_swing": gp.THIGH_SWING, "shin_lift": gp.SHIN_LIFT,
                 "stand_cmd": gp.STAND_CMD, "legs": gp.REF_LEGS, "max_amp": 0.25},
    }
    json.dump(meta, open(os.path.join(args.out, "policy.json"), "w"), indent=1)
    print("OFFSETS action", np.round(meta["default_joint_pos"], 3).tolist(),
          "| articulation default", np.round(meta["articulation_default_joint_pos"], 3).tolist(), flush=True)

    # --- parity rollout ---
    rec = {k: [] for k in ("ang_vel", "gravity", "command", "q", "qd", "prev_action", "t", "obs", "raw", "target")}
    vel_cmd = base.command_manager.get_term("base_velocity")
    with torch.inference_mode():
        for vx, vy, wz in CASES:
            env.reset()
            for _ in range(args.steps):
                vel_cmd.vel_command_b[:] = torch.tensor([vx, vy, wz], device=dev)
                obs = env.get_observations()
                st = obs["student"] if not isinstance(obs, tuple) else obs[0]["student"]
                a = policy(obs)
                d = robot.data
                rec["ang_vel"].append(d.root_ang_vel_b[0].cpu().numpy())
                rec["gravity"].append(d.projected_gravity_b[0].cpu().numpy())
                rec["command"].append(base.command_manager.get_command("base_velocity")[0].cpu().numpy())
                rec["q"].append(d.joint_pos[0].cpu().numpy())
                rec["qd"].append(d.joint_vel[0].cpu().numpy())
                rec["prev_action"].append(base.action_manager.action[0].cpu().numpy())
                rec["t"].append(float(base.episode_length_buf[0]) * base.step_dt)
                rec["obs"].append(st[0].cpu().numpy())
                rec["raw"].append(a[0].cpu().numpy())
                env.step(a)
                rec["target"].append(term.processed_actions[0].cpu().numpy())
    np.savez(os.path.join(args.out, "parity.npz"), **{k: np.array(v) for k, v in rec.items()})
    print(f"EXPORTED {args.out}: obs {sum(dims)} = " + " + ".join(f"{n}({d})" for n, d in zip(names, dims)), flush=True)


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)   # app.close() can hang after the export is written
