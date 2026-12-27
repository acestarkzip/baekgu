r"""Measure joint load of a trained Yertle policy while walking (headless, Isaac Lab).

For fixed commands (stop / forward / backward / left / right / turn) it reports fall rate,
velocity tracking, and per-joint torque and speed use against a servo's stall, rated
(continuous) torque and no-load speed, plus an estimated total servo current.

Run from the repo root:
    $LAB/isaaclab.sh -p experiments/servo-c018/eval_walk_load.py --headless \
        --checkpoint <run>/model_499.pt --stall 2.94 --rated 0.98 --vmax 4.71 --label C018

Notes
- applied_torque of an implicit actuator is the clipped PD torque Isaac Lab computes, an
  estimate of what PhysX applies. Current is estimated as |tau| / stall * stall_current.
- Simulation evidence only; heat, voltage sag and real mass distribution are not modelled.
- --linkage CSV (q_thigh_rad, q_knee_rad, dm_dthigh, dm_dknee on a regular grid) converts thigh
  and knee joint torque/speed to SERVO side for a body-mounted knee servo driving the knee
  through a linkage (virtual work, tau_joint = J^T tau_motor with J = [[1, 0], [dm/dthigh, dm/dknee]]):
      knee servo  tau = tau_knee / (dm/dknee),  speed = dm/dthigh * qd_thigh + dm/dknee * qd_knee
      thigh servo tau = tau_thigh - dm/dthigh * tau_knee_servo
  Nearest grid point per leg and step; poses outside the grid count as stall (no extrapolation).
  Several CSVs (comma-separated) are evaluated on the same rollout, after a joint-side row.
  Shoulders unchanged. Grid sign/zero conventions must
  match the URDF (state which CSV was used next to the result).
- --policy FOLDER runs an exported policy (robot/deploy/export_policy.py or mujoco_sim/mjlab_export.py) instead of a
  checkpoint, in the environment of --student: the way to try a policy trained in mjlab (MuJoCo) on PhysX.
- --servo_pairs gives every env another rotor inertia, kp and kv out of those that reproduce the measured no-load logs
  (mujoco_sim/policy_walk.py servo_pair, as in policy_walk.py --pairs). Instead of --armature.
"""

import argparse
import math
import os
import sys

import torch  # noqa: F401  (import order: before the Kit app, as in isaac_lab/play.py)
from rsl_rl.runners import OnPolicyRunner

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", default=None)
parser.add_argument("--policy", default=None, help="exported policy folder (policy.json, policy.npz) instead of --checkpoint")
parser.add_argument("--compare", default=None, help="with --checkpoint: exported folder of the same policy; prints where the two differ")
parser.add_argument("--stale_command", action="store_true",
                    help="with --checkpoint: as until 2026-12-28, the policy reads its input before the test command is set, so after a "
                         "restart or a new command it sees one step of another command. #6 fell 11-12 times that way, 1 time without")
parser.add_argument("--servo_pairs", action="store_true",
                    help="every env another servo (inertia, kp, kv) that fits the measured no-load logs; instead of --armature")
parser.add_argument("--num_envs", type=int, default=64)
parser.add_argument("--seed", type=int, default=None, help="other random draws (start pose, servo strength, delay, noise): repeat a run to see how much falls vary")
parser.add_argument("--seconds", type=float, default=10.0, help="per command case")
parser.add_argument("--stall", type=float, default=2.94, help="N·m")
parser.add_argument("--rated", type=float, default=0.98, help="N·m, 0 = unknown")
parser.add_argument("--vmax", type=float, default=4.71, help="rad/s")
parser.add_argument("--stall_current", type=float, default=2.7, help="A per servo at stall")
parser.add_argument("--label", default="servo")
parser.add_argument("--csv", default=None, help="also write per model/case/actuator-group (shoulder, thigh, knee) stats to this CSV")
parser.add_argument("--linkage", default=None, help="linkage CSV(s), comma-separated: also report servo-side thigh/knee torque and speed for each, on the same rollout")
parser.add_argument("--student", action="store_true",
                    help="checkpoint is a distilled student (isaac_lab/distill.py): deployable observations only")
parser.add_argument("--accel", type=float, default=None,
                    help="override servo-profile setpoint accel rad/s^2 (0 = off, for policies trained without it)")
parser.add_argument("--delay_min", type=int, default=None, help="override minimum delay steps (0 for pre-profile policies)")
parser.add_argument("--delay_max", type=int, default=None,
                    help="override maximum delay steps (trained 2 = 40 ms; servos alone measured 35-45 ms, so also check 3)")
parser.add_argument("--link_profile", action="store_true",
                    help="servo acceleration and speed caps on the servo side of the knee linkage (servo_model.py profile_linkage)")
parser.add_argument("--nominal", action="store_true",
                    help="turn off servo-model randomization (delay, strength, offset) from apply_robust.py")
parser.add_argument("--shoulder_mass", action="store_true",
                    help="D2 mass layout ESTIMATE: thigh+knee servos and structure on each shoulder link (133.3 g, COM from "
                         "hardware/d2/clearance_H/REVIEW.md), same total mass (taken from the base)")
parser.add_argument("--armature", type=float, default=None,
                    help="joint-side rotor inertia kg*m^2 for all leg actuators (sim had none; SO-ARM100 STS3215 MuJoCo 0.028, our current-log upper bound ~0.018)")
parser.add_argument("--extra_mass", type=float, default=None,
                    help="kg added to the base, fixed for every env (URDF total 2.15 kg); default keeps training randomisation")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if (args.checkpoint is None) == (args.policy is None):
    parser.error("give either --checkpoint or --policy")
if args.servo_pairs and args.armature is not None:
    parser.error("--servo_pairs sets the inertia itself: leave --armature out")
if args.policy and (args.compare or args.stale_command):
    parser.error("--compare and --stale_command need --checkpoint")
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

sys.path.insert(0, os.getcwd())
import isaac_lab  # noqa: F401,E402  (registers tasks)
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY  # noqa: E402
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CASES = [  # name, vx, vy, yaw rate
    ("stop", 0.0, 0.0, 0.0),
    ("forward", 0.3, 0.0, 0.0),
    ("backward", -0.2, 0.0, 0.0),
    ("left", 0.0, 0.15, 0.0),
    ("right", 0.0, -0.15, 0.0),
    ("turn", 0.0, 0.0, 0.8),
]


def load_linkage(path, device):
    import csv
    rows = list(csv.DictReader(open(path)))
    th = sorted({float(r["q_thigh_rad"]) for r in rows})
    kn = sorted({float(r["q_knee_rad"]) for r in rows})
    dt = torch.full((len(th), len(kn)), float("nan"))
    dk = torch.full((len(th), len(kn)), float("nan"))
    for r in rows:
        if r["dm_dknee"] in ("", "None"):
            continue
        i, j = th.index(float(r["q_thigh_rad"])), kn.index(float(r["q_knee_rad"]))
        dt[i, j], dk[i, j] = float(r["dm_dthigh"]), float(r["dm_dknee"])
    missing = int(torch.isnan(dk).sum())
    print(f"linkage: {path}  grid {len(th)}x{len(kn)}  missing {missing}")
    return torch.tensor(th, device=device), torch.tensor(kn, device=device), dt.to(device), dk.to(device)


def servo_side(link, names, q, qd, tau):
    """Return (tau, qd) with thigh/shin columns replaced by servo-side values."""
    th_g, kn_g, dt_g, dk_g = link
    tau, qd = tau.clone(), qd.clone()
    for leg in ("lf", "rf", "lb", "rb"):
        it, ik = names.index(f"{leg}_thigh"), names.index(f"{leg}_shin")
        i = (q[:, it:it + 1] - th_g).abs().argmin(dim=1)
        j = (q[:, ik:ik + 1] - kn_g).abs().argmin(dim=1)
        dmt, dmk = dt_g[i, j], dk_g[i, j]
        # outside the grid (beyond half a cell): no extrapolation, mark NaN so it is counted as stall
        out = ((q[:, it] < th_g[0] - 0.5 * (th_g[1] - th_g[0])) | (q[:, it] > th_g[-1] + 0.5 * (th_g[-1] - th_g[-2]))
               | (q[:, ik] < kn_g[0] - 0.5 * (kn_g[1] - kn_g[0])) | (q[:, ik] > kn_g[-1] + 0.5 * (kn_g[-1] - kn_g[-2])))
        dmk = torch.where(out, torch.full_like(dmk, float("nan")), dmk)
        tk = tau[:, ik] / dmk
        tt = tau[:, it] - dmt * tk
        vk = dmt * qd[:, it] + dmk * qd[:, ik]
        tau[:, ik], tau[:, it], qd[:, ik] = tk, tt, vk
    return tau, qd


# D2 shoulder link ESTIMATE (GPT 2026-12-22, PR 38 + reply): offsets from the thigh axis T, URDF axes,
# left legs (right legs mirror y). T = (0.025, +-0.027, 0) in the shoulder frame.
SHOULDER_PARTS = [  # (kg, dx, dy, dz) from T
    (0.055, 0.0, 0.020073, 0.012801),        # thigh servo
    (0.055, 0.020, 0.020073, -0.032801),     # knee servo
    (0.023305, 0.008297, -0.022802, -0.010024),  # shoulder structure
]
SERVO_BOX = (0.0452, 0.0247, 0.035)


def apply_shoulder_mass(robot):
    import numpy as np
    view = robot.root_physx_view
    masses, coms, inertias = view.get_masses().clone(), view.get_coms().clone(), view.get_inertias().clone()
    names = robot.body_names
    m_tot = sum(p[0] for p in SHOULDER_PARTS)
    moved = 0.0
    for leg in ("lf", "rf", "lb", "rb"):
        b = names.index(f"{leg}_shoulder")
        sy = 1.0 if leg[0] == "l" else -1.0
        pts = np.array([[0.025 + dx, sy * (0.027 + dy), dz] for _, dx, dy, dz in SHOULDER_PARTS])
        ms = np.array([p[0] for p in SHOULDER_PARTS])
        c = (ms[:, None] * pts).sum(0) / m_tot
        I = np.zeros((3, 3))
        for mi, r in zip(ms, pts - c):
            I += mi * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        a, bb, cc = SERVO_BOX
        I += 2 * np.diag([0.055 * (bb**2 + cc**2) / 12, 0.055 * (a**2 + cc**2) / 12, 0.055 * (a**2 + bb**2) / 12])
        moved += m_tot - float(masses[0, b])
        masses[:, b] = m_tot
        coms[:, b, :3] = torch.tensor(c, dtype=coms.dtype)
        inertias[:, b] = torch.tensor(I.reshape(-1), dtype=inertias.dtype)
        print(f"shoulder_mass {leg}: {m_tot*1000:.1f} g, COM {np.round(c, 4).tolist()} m")
    base_i = names.index("base_link")
    masses[:, base_i] -= moved
    ids = torch.arange(masses.shape[0])
    view.set_masses(masses, ids)
    view.set_coms(coms, ids)
    view.set_inertias(inertias, ids)
    print(f"shoulder_mass: moved {moved*1000:.0f} g from base_link (now {float(masses[0, base_i]):.3f} kg)")


def apply_servo_pairs(robot):
    sys.path.insert(0, os.path.join(HERE, "..", "..", "mujoco_sim"))
    from policy_walk import servo_pair
    u = torch.rand(2, robot.num_instances, 1, generator=torch.Generator().manual_seed(args.seed or 0))
    J, kp, kv = (x.expand(-1, robot.num_joints).clone().to(robot.device) for x in servo_pair(u[0], u[1]))
    robot.write_joint_armature_to_sim(J)
    robot.write_joint_stiffness_to_sim(kp)
    robot.write_joint_damping_to_sim(kv)
    for act in robot.actuators.values():                    # the torque estimate of the implicit actuator uses its own copy
        act.armature[:], act.stiffness[:], act.damping[:] = (x[:, act.joint_indices] for x in (J, kp, kv))
    print(f"servo pairs: inertia {J.min():.4f}..{J.max():.4f} kg*m^2, kp {kp.min():.0f}..{kp.max():.0f}, kv {kv.min():.2f}..{kv.max():.2f}")


def compare_with_export(folder, policy, base, target_now):
    """Wrap a checkpoint policy: every step, set its action and observation against the exported copy of the same policy."""
    import json
    from isaac_lab import gait_prior
    sys.path.insert(0, HERE)
    from exported_policy import NOISE, BatchPolicy
    ex = BatchPolicy(folder, args.num_envs, base.device)
    m, robot, term = ex.meta, base.scene["robot"], base.action_manager.get_term("joint_pos")
    seen = [robot.data.joint_names.index(j) for j in m["obs_joint_names"]]
    offset = term._offset[0].tolist() if torch.is_tensor(term._offset) else term._offset
    here = dict(action_joint_names=list(term._joint_names), default_joint_pos=offset, action_scale=term.cfg.scale, raw_limit=term.cfg.raw_limit,
                period=term.cfg.period, thigh_swing=gait_prior.THIGH_SWING, shin_lift=gait_prior.SHIN_LIFT,
                obs_default_joint_pos=robot.data.default_joint_pos[0].tolist(), clip=term._clip[0].tolist() if term.cfg.clip else None)
    there = {k: m["trot"].get(k, m.get(k)) for k in here}
    for k in here:
        a, b = here[k], there[k]
        same = a == b if k == "action_joint_names" or a is None or b is None else \
            torch.allclose(torch.as_tensor(a, dtype=torch.float32), torch.as_tensor(b, dtype=torch.float32), atol=1e-5)
        print(f"compare setting {k}: " + ("same" if same else f"DIFFERENT, here {json.dumps(a)}, export {json.dumps(b)}"))
    names, dims = [o["name"] for o in m["obs_terms"]], [o["dim"] for o in m["obs_terms"]]
    worst = {("first", n): 0.0 for n in names} | {("later", n): 0.0 for n in names}
    net = [0.0]

    def wrapped(obs):
        raw = policy(obs)
        x, d = obs["student"], robot.data
        net[0] = max(net[0], float((ex.net(x) - raw).abs().max()))
        fresh = base.episode_length_buf == 0
        ex.last[fresh] = 0.0
        clean = ex.observe(d.root_ang_vel_b, d.projected_gravity_b, target_now["cmd"].expand(args.num_envs, 3), d.joint_pos[:, seen],
                           d.joint_vel[:, seen], base.episode_length_buf * base.step_dt)
        ex.last = raw.clone()
        first = fresh if target_now["cmd"] is target_now.get("seen") else torch.ones_like(fresh)
        target_now["seen"] = target_now["cmd"]
        for n, e in zip(names, (x - clean).abs().split(dims, dim=1)):
            for part, rows in (("first", first), ("later", ~first)):
                if rows.any():
                    worst[part, n] = max(worst[part, n], float(e[rows].max()))
        return raw

    def report():
        print(f"compare network: largest action difference on the same input {net[0]:.1e}")
        for n in names:
            print(f"compare input {n}: largest difference {worst['first', n]:.3f} on the first step after a restart or new command, "
                  f"{worst['later', n]:.3f} later (sensor noise allows {NOISE.get(n, 0.0)})")
    return wrapped, report


def main():
    exported = None
    if args.student or args.policy:
        from isaac_lab.distill_env_cfg import YertleFlatDistillEnvCfg
        env_cfg = YertleFlatDistillEnvCfg()
    else:
        env_cfg = YertleFlatEnvCfg_PLAY()
    env_cfg.scene.num_envs = args.num_envs
    if args.seed is not None:
        env_cfg.seed = args.seed
    if args.accel is not None and hasattr(env_cfg.actions.joint_pos, "accel_limit"):
        env_cfg.actions.joint_pos.accel_limit = args.accel      # 0 = off (policies trained before the servo profile)
    if args.delay_min is not None and hasattr(env_cfg.actions.joint_pos, "delay_min_steps"):
        env_cfg.actions.joint_pos.delay_min_steps = args.delay_min
    if args.delay_max is not None or args.link_profile:     # refuse to run a check that would silently do nothing
        term_cfg = env_cfg.actions.joint_pos
        if not hasattr(term_cfg, "profile_linkage"):
            sys.exit("isaac_lab/servo_model.py is older than these options: run apply_servo_profile.py again")
        if args.link_profile and term_cfg.accel_limit <= 0:
            sys.exit("--link_profile needs an acceleration limit: add --accel (40 measured on the trot, 30.5 cautious)")
        if args.delay_max is not None:
            term_cfg.delay_steps = args.delay_max
        term_cfg.profile_linkage = args.link_profile
        print(f"servo profile: accel {term_cfg.accel_limit} rad/s^2, knee limits on the "
              f"{'servo' if args.link_profile else 'joint'} side, delay {term_cfg.delay_min_steps}-{term_cfg.delay_steps} steps")
    if args.nominal:
        for k in ("delay_steps", "strength_range", "offset_range"):
            if hasattr(env_cfg.actions.joint_pos, k):
                setattr(env_cfg.actions.joint_pos, k, 0)
    if args.policy:
        import json
        from isaac_lab import gait_prior
        sys.path.insert(0, HERE)
        from exported_policy import BatchPolicy, set_action
        with open(os.path.join(args.policy, "policy.json")) as f:
            set_action(json.load(f), env_cfg.actions.joint_pos, gait_prior)
    cmd = env_cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_standing_envs = 0.0
    cmd.rel_heading_envs = 0.0
    cmd.resampling_time_range = (1.0e6, 1.0e6)
    if args.armature is not None:
        for _n, _a in env_cfg.scene.robot.actuators.items():
            _a.armature = args.armature
        print(f"armature override: {args.armature} kg*m^2 on actuators {list(env_cfg.scene.robot.actuators)}")
        if getattr(env_cfg.events, "randomize_armature", None) is not None:
            env_cfg.events.randomize_armature = None  # fixed value, not the training randomization (#8)
            print("armature randomization event off")
    if args.servo_pairs and getattr(env_cfg.events, "randomize_armature", None) is not None:
        env_cfg.events.randomize_armature = None
        print("armature randomization event off")
    if args.extra_mass is not None:
        env_cfg.events.add_base_mass.params["mass_distribution_params"] = (args.extra_mass, args.extra_mass)
        env_cfg.events.add_base_mass.params["operation"] = "add"
    env_cfg.episode_length_s = max(env_cfg.episode_length_s, args.seconds + 5.0)

    task = "Isaac-Velocity-Flat-Yertle-Distill-v0" if args.student or args.policy else "Isaac-Velocity-Flat-Yertle-Play-v0"
    env = gym.make(task, cfg=env_cfg)
    if args.shoulder_mass:
        apply_shoulder_mass(env.unwrapped.scene["robot"])
    if args.servo_pairs:
        apply_servo_pairs(env.unwrapped.scene["robot"])
    env = RslRlVecEnvWrapper(env)
    runner = None
    if args.policy:
        exported = BatchPolicy(args.policy, args.num_envs, env.unwrapped.device)
    elif args.student:
        from rsl_rl.runners import DistillationRunner
        from isaac_lab.rsl_rl_distill_cfg import YertleFlatDistillationRunnerCfg
        runner = DistillationRunner(env, YertleFlatDistillationRunnerCfg().to_dict(), log_dir=None,
                                    device=env.unwrapped.device)
    else:
        runner = OnPolicyRunner(env, YertleFlatPPORunnerCfg().to_dict(), log_dir=None, device=env.unwrapped.device)
    base = env.unwrapped
    robot = base.scene["robot"]
    compare, target_now = None, {}
    if exported is None:
        runner.load(args.checkpoint)
        policy = runner.get_inference_policy(device=base.device)
        if args.compare:
            policy, compare = compare_with_export(args.compare, policy, base, target_now)
    else:
        act_names = list(base.action_manager.get_term("joint_pos")._joint_names)
        seen = [robot.data.joint_names.index(j) for j in exported.meta["obs_joint_names"]]
        sent = [exported.meta["action_joint_names"].index(j) for j in act_names]

        def policy(_obs):
            d = robot.data
            raw = exported.act(d.root_ang_vel_b, d.projected_gravity_b, base.command_manager.get_command("base_velocity"),
                               d.joint_pos[:, seen], d.joint_vel[:, seen], base.episode_length_buf * base.step_dt, noise=True)
            return raw[:, sent]
        print(f"exported policy: {args.policy}, {exported.norm[0].numel() if exported.norm else '?'} inputs, "
              f"trot reference {'on' if exported.meta['trot']['shin_lift'] else 'off'}")
    models = [("joint", None)]
    for path in (args.linkage.split(",") if args.linkage else []):
        models.append((os.path.splitext(os.path.basename(path))[0], load_linkage(path, base.device)))
    term = base.command_manager.get_term("base_velocity")
    names = robot.data.joint_names
    sensor = base.scene.sensors["contact_forces"]
    feet = [sensor.body_names.index(b) for b in ("lf_shin", "rb_shin", "rf_shin", "lb_shin")]
    steps = int(args.seconds / base.step_dt)
    settle = int(1.0 / base.step_dt)

    side = "joint side" + (" + SERVO side via linkage (thigh, knee) per model" if len(models) > 1 else "")
    print(f"\n# {args.label}: {side}; stall {args.stall} N·m, rated {args.rated or '?'} N·m, vmax {args.vmax} rad/s, "
          f"{args.num_envs} envs x {args.seconds:.0f} s per case")
    print("model                case      falls  vx_cmd vx_meas  height  tauRMSmax  RMS/rated  tauPeak  sat%   vel@lim%  I_mean  I_p95  trot%  worst joint")
    summary = []
    csv_rows = []
    track = []  # per case: vy, yaw rate, mean front/rear thigh and knee angle
    th_f = [i for i, nm in enumerate(names) if nm.endswith("f_thigh")]
    th_b = [i for i, nm in enumerate(names) if nm.endswith("b_thigh")]
    kn_f = [i for i, nm in enumerate(names) if nm.endswith("f_shin")]
    kn_b = [i for i, nm in enumerate(names) if nm.endswith("b_shin")]
    with torch.inference_mode():
        for name, vx, vy, wz in CASES:
            obs = env.get_observations()
            obs = obs[0] if isinstance(obs, tuple) else obs
            target = torch.tensor([vx, vy, wz], device=base.device)
            target_now["cmd"] = target
            falls = early = 0
            fell = torch.zeros(args.num_envs, dtype=torch.bool, device=base.device)
            n = 0
            vx_meas, heights = [], []
            vy_sum = wz_sum = 0.0
            pose_sum = torch.zeros(4, device=base.device)
            rng = [9.0, -9.0, 9.0, -9.0]  # thigh lo/hi, knee lo/hi (rad; 1st/99th pct over envs, extreme over steps)
            trot = 0.0
            z = lambda: torch.zeros(len(names), device=base.device)  # noqa: E731
            acc = {m: dict(tau_sq=z(), peak=0.0, sat=0.0, vel_lim=0.0, currents=[], j_peak=z(), j_sat=z(),
                           j_vlim=z(), j_vsq=z(), j_vpeak=z(), j_tabs=z()) for m, _ in models}
            for k in range(settle + steps):
                term.vel_command_b[:] = target
                if exported is None and not args.stale_command:
                    obs = env.get_observations()
                    obs = obs[0] if isinstance(obs, tuple) else obs
                age = base.episode_length_buf.clone()
                obs, _, dones, extras = env.step(policy(obs))
                obs = obs[0] if isinstance(obs, tuple) else obs
                if exported is not None:
                    exported.reset(dones.bool())
                if k < settle:
                    continue
                timeouts = extras.get("time_outs", torch.zeros_like(dones))
                down = dones.bool() & ~timeouts.bool()
                falls += int(down.sum())
                early += int((down & (age * base.step_dt < 2.0)).sum())
                fell |= down
                n += 1
                vx_meas.append(float(robot.data.root_lin_vel_b[:, 0].mean()))
                heights.append(float(robot.data.root_pos_w[:, 2].mean()))
                vy_sum += float(robot.data.root_lin_vel_b[:, 1].mean())
                wz_sum += float(robot.data.root_ang_vel_b[:, 2].mean())
                q = robot.data.joint_pos
                pose_sum += torch.stack([q[:, th_f].mean(), q[:, th_b].mean(), q[:, kn_f].mean(), q[:, kn_b].mean()])
                qt = torch.cat([q[:, th_f].flatten(), q[:, th_b].flatten()])
                qk = torch.cat([q[:, kn_f].flatten(), q[:, kn_b].flatten()])
                pt = torch.quantile(qt, torch.tensor([0.01, 0.99], device=qt.device)).tolist()
                pk = torch.quantile(qk, torch.tensor([0.01, 0.99], device=qk.device)).tolist()
                rng = [min(rng[0], pt[0]), max(rng[1], pt[1]), min(rng[2], pk[0]), max(rng[3], pk[1])]
                c = sensor.data.net_forces_w[:, feet, :].norm(dim=-1) > 1.0  # lf rb rf lb
                diag = (c[:, 0] & c[:, 1] & ~c[:, 2] & ~c[:, 3]) | (~c[:, 0] & ~c[:, 1] & c[:, 2] & c[:, 3])
                trot += float(diag.float().mean())
                for m, link in models:
                    a = acc[m]
                    tau, vel = robot.data.applied_torque, robot.data.joint_vel
                    if link is not None:
                        tau, vel = servo_side(link, names, robot.data.joint_pos, vel, tau)
                        tau = torch.nan_to_num(tau, nan=args.stall)
                    tau, vel = tau.abs(), vel.abs()
                    a["tau_sq"] += (tau ** 2).mean(dim=0)
                    a["peak"] = max(a["peak"], float(tau.max()))
                    a["sat"] += float((tau >= 0.98 * args.stall).float().mean())
                    a["vel_lim"] += float((vel >= 0.95 * args.vmax).float().mean())
                    a["currents"].append((tau / args.stall * args.stall_current).sum(dim=1))
                    a["j_peak"] = torch.maximum(a["j_peak"], tau.max(dim=0).values)
                    a["j_sat"] += (tau >= 0.98 * args.stall).float().mean(dim=0)
                    a["j_vlim"] += (vel >= 0.95 * args.vmax).float().mean(dim=0)
                    a["j_vsq"] += (vel ** 2).mean(dim=0)
                    a["j_vpeak"] = torch.maximum(a["j_vpeak"], vel.max(dim=0).values)
                    a["j_tabs"] += tau.mean(dim=0)
            pose = (pose_sum / n * 180 / math.pi).tolist()
            track.append((name, vy, vy_sum / n, wz, wz_sum / n, falls, pose, rng, int(fell.sum()), early))
            for m, _ in models:
                a = acc[m]
                rms = (a["tau_sq"] / n).sqrt()
                j = int(rms.argmax())
                cur = torch.cat(a["currents"])
                ratio = f"{float(rms[j]) / args.rated * 100:7.0f}%" if args.rated > 0 else "      ?"
                row = (f"{m[:20]:20s} {name:9s} {falls:5d}  {vx:+.2f}   {sum(vx_meas) / n:+.2f}   {sum(heights) / n:.3f}   "
                       f"{float(rms[j]):6.2f}     {ratio}   {a['peak']:5.2f}  {a['sat'] / n * 100:5.1f}   "
                       f"{a['vel_lim'] / n * 100:6.1f}   {float(cur.mean()):5.1f}  {float(cur.quantile(0.95)):5.1f}  "
                       f"{trot / n * 100:5.1f}  {names[j]}")
                print(row, flush=True)
                summary.append(row)
                if args.csv:
                    for grp, key in (("shoulder", "_shoulder"), ("thigh", "_thigh"), ("knee", "_shin")):
                        idx = [i for i, nm in enumerate(names) if nm.endswith(key)]
                        r = rms[idx]
                        csv_rows.append(dict(
                            label=args.label, extra_mass=args.extra_mass, model=m, case=name, group=grp,
                            falls=falls, vx_cmd=vx, vx_meas=round(sum(vx_meas) / n, 3),
                            tau_rms_max=round(float(r.max()), 3), tau_rms_mean=round(float(r.mean()), 3),
                            rms_over_rated_max=round(float(r.max()) / args.rated, 3) if args.rated > 0 else "",
                            tau_peak=round(float(a["j_peak"][idx].max()), 3),
                            sat_pct=round(float(a["j_sat"][idx].mean()) / n * 100, 2),
                            vel_rms_max=round(float((a["j_vsq"][idx] / n).sqrt().max()), 3),
                            vel_peak=round(float(a["j_vpeak"][idx].max()), 3),
                            vel_at_lim_pct=round(float(a["j_vlim"][idx].mean()) / n * 100, 2),
                            current_group_mean_A=round(float(a["j_tabs"][idx].sum()) / n / args.stall * args.stall_current, 2),
                            worst_joint=names[idx[int(r.argmax())]]))
    print(f"\n# {args.label}: tracking and posture (mean over {args.num_envs} envs; angles in deg, design stance thigh +20.1 / knee -29.8)")
    print("case      falls  vy_cmd vy_meas  yaw_cmd yaw_meas  thigh_F thigh_R  knee_F  knee_R  thigh_range_rad  knee_range_rad  robots_fell  falls_within_2s_of_start")
    for name, vy, vym, wz, wzm, falls, (tf, tb, kf, kb), r, robots, early in track:
        print(f"{name:9s} {falls:5d}  {vy:+.2f}   {vym:+.2f}    {wz:+.2f}    {wzm:+.2f}    {tf:+6.1f}  {tb:+6.1f}  {kf:+6.1f}  {kb:+6.1f}"
              f"  {r[0]:+.2f}..{r[1]:+.2f}     {r[2]:+.2f}..{r[3]:+.2f}  {robots:4d}  {early:4d}", flush=True)
    if compare:
        compare()
    print("range = 관절 각도 범위(rad, 모든 다리; 매 스텝 env 1~99% 구간의 최솟값/최댓값). CAD 간섭 검사 범위에 쓴다.")
    print("\nfalls = 넘어진 횟수 합계(넘어지면 다시 시작하므로 env 수보다 클 수 있음). RMS/rated 100% 이상 = 연속 보행 시 과열 위험. "
          "vel@lim% = 관절 속도가 무부하 속도의 95% 이상인 비율(높으면 속도 부족). I = 서보 12개 합계 추정 전류(A). "
          "trot% = 대각선 두 발(lf+rb 또는 rf+lb)만 땅에 닿아 있는 시간 비율(걷는 중 높을수록 트롯에 가까움).")
    if args.csv and csv_rows:
        import csv
        new = not os.path.exists(args.csv)
        with open(args.csv, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
            if new:
                w.writeheader()
            w.writerows(csv_rows)
        print(f"wrote {len(csv_rows)} rows to {args.csv}")
    sys.stdout.flush()      # app.close() can end the process and drop what is still buffered
    env.close()
    app.close()


if __name__ == "__main__":
    main()
