"""BAEKGU trot gait prior for Isaac Lab (added by apply_gait_trot.py, 2026-12-21).

A phase clock tells the policy where it is in a trot cycle, and two rewards ask
for the diagonal pairs (lf+rb, rf+lb) to alternate stance/swing with the swing
feet lifted a few cm. With a zero command all four feet should stay down.
The same clock is trivial to compute on the real robot (time since start).
"""

import math

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import quat_apply

PERIOD_S = 0.5                       # full trot cycle (two steps)
FEET = ["lf_shin", "rb_shin", "rf_shin", "lb_shin"]   # pair A = first two, pair B = last two
FOOT_OFFSET = (0.0, 0.0, -0.134)     # foot tip in the shin frame (m)
STAND_CMD = 0.05                     # below this |command| the robot should stand


def _phase(env, period):
    t = env.episode_length_buf.float() * env.step_dt
    return torch.remainder(t / period, 1.0)


def _moving(env, command_name):
    c = env.command_manager.get_command(command_name)
    return (torch.norm(c[:, :2], dim=1) + torch.abs(c[:, 2])) > STAND_CMD


def _desired_stance(env, period, command_name):
    """(N, 4) bool, FEET order. Pair A on the ground in the first half-cycle."""
    a = _phase(env, period) < 0.5
    stance = torch.stack([a, a, ~a, ~a], dim=1)
    still = ~_moving(env, command_name)
    stance[still] = True
    return stance


def phase_obs(env, period: float = PERIOD_S):
    p = 2.0 * math.pi * _phase(env, period)
    return torch.stack([torch.sin(p), torch.cos(p)], dim=-1)


def trot_contact(env, sensor_cfg: SceneEntityCfg, command_name: str = "base_velocity",
                 period: float = PERIOD_S, threshold: float = 1.0):
    """Fraction of feet (0..1) whose contact state matches the trot schedule."""
    sensor = env.scene.sensors[sensor_cfg.name]
    f = sensor.data.net_forces_w_history[:, :, sensor_cfg.body_ids, :].norm(dim=-1).max(dim=1)[0]
    contact = f > threshold
    want = _desired_stance(env, period, command_name)
    return (contact == want).float().mean(dim=1)


def swing_clearance(env, asset_cfg: SceneEntityCfg, command_name: str = "base_velocity",
                    period: float = PERIOD_S, target: float = 0.035):
    """Swing feet height above the lowest foot, saturated at `target` (0..1). Zero when standing."""
    robot = env.scene[asset_cfg.name]
    pos = robot.data.body_pos_w[:, asset_cfg.body_ids, :]
    quat = robot.data.body_quat_w[:, asset_cfg.body_ids, :]
    off = torch.tensor(FOOT_OFFSET, device=pos.device).expand_as(pos)
    tip_z = (pos + quat_apply(quat.reshape(-1, 4), off.reshape(-1, 3)).reshape(pos.shape))[..., 2]
    h = tip_z - tip_z.min(dim=1, keepdim=True)[0]
    swing = ~_desired_stance(env, period, command_name)
    r = (torch.clamp(h, max=target) / target * swing.float()).sum(dim=1) / 2.0
    return r * _moving(env, command_name).float()


# --- trot step 3: reference joint trajectory (added 2026-12-21) ---
REF_JOINTS = ["lf_thigh", "rb_thigh", "rf_thigh", "lb_thigh", "lf_shin", "rb_shin", "rf_shin", "lb_shin"]
THIGH_SWING = 0.16   # rad fore-aft at 0.30 m/s (0.075 m stance stroke / 0.235 m leg)
SHIN_LIFT = 0.40     # rad extra knee bend at mid-swing (about 2.5 cm foot lift)


def reference_joints(env, asset_cfg, command_name="base_velocity", period=PERIOD_S):
    """(N, 8) target thigh/shin angles for a trot around the default (standing) pose.

    Knee-back convention: +thigh moves the foot backward, more negative shin lifts it.
    Stance half: thigh sweeps -a -> +a (foot pushes back). Swing half: +a -> -a with
    the knee bent by SHIN_LIFT * sin. a scales with the forward command; zero command
    gives the standing pose.
    """
    robot = env.scene[asset_cfg.name]
    q0 = robot.data.default_joint_pos[:, asset_cfg.joint_ids]
    phi = _phase(env, period).unsqueeze(1)
    s = torch.remainder(phi + torch.tensor([0.0, 0.0, 0.5, 0.5], device=q0.device), 1.0)  # lf rb | rf lb
    stance = s < 0.5
    u = torch.where(stance, s / 0.5, (s - 0.5) / 0.5)              # 0..1 within the half
    sweep = torch.where(stance, 2.0 * u - 1.0, 1.0 - 2.0 * u)       # -1..1 then 1..-1
    c = env.command_manager.get_command(command_name)
    a = (THIGH_SWING * c[:, 0] / 0.30).clamp(-0.25, 0.25).unsqueeze(1)
    lift = torch.where(stance, torch.zeros_like(u), torch.sin(math.pi * u)) * SHIN_LIFT
    moving = _moving(env, command_name).float().unsqueeze(1)
    thigh = q0[:, :4] + a * sweep * moving
    shin = q0[:, 4:] - lift * moving
    return torch.cat([thigh, shin], dim=1)


def joint_ref_tracking(env, asset_cfg: SceneEntityCfg, command_name: str = "base_velocity",
                       period: float = PERIOD_S, sigma: float = 0.2):
    """exp(-mean squared error / sigma^2) between thigh/shin angles and the trot reference (0..1)."""
    robot = env.scene[asset_cfg.name]
    q = robot.data.joint_pos[:, asset_cfg.joint_ids]
    err = (q - reference_joints(env, asset_cfg, command_name, period)).pow(2).mean(dim=1)
    return torch.exp(-err / sigma ** 2)


# --- trot step 4: feet under the hips (added 2026-12-21) ---
# gait_diag on step 3: front feet +0.28 m (hip +0.115), rear -0.25 m (hip -0.124), front thigh and
# shin pinned at their clip limits, body pitched 0.2 rad nose-down, rear thighs ~1.9 N.m while standing.
# The policy braces with a long fore-aft stance; with knees pointing back, reaching forward = folded.
PLACE_FEET = ["lf_shin", "rf_shin", "lb_shin", "rb_shin"]
HIP_X = (0.115, 0.115, -0.124, -0.124)   # thigh pivots in the base frame (URDF shoulder + thigh origins)


def feet_fore_aft_excess(env, asset_cfg: SceneEntityCfg, tolerance: float = 0.06):
    """Sum over feet of how far (m) the foot tip is beyond +-tolerance from its hip, along body x."""
    from isaaclab.utils.math import quat_apply_inverse
    robot = env.scene[asset_cfg.name]
    pos = robot.data.body_pos_w[:, asset_cfg.body_ids, :]
    quat = robot.data.body_quat_w[:, asset_cfg.body_ids, :]
    off = torch.tensor(FOOT_OFFSET, device=pos.device).expand_as(pos)
    tip = pos + quat_apply(quat.reshape(-1, 4), off.reshape(-1, 3)).reshape(pos.shape)
    n = tip.shape[1]
    rel = quat_apply_inverse(robot.data.root_quat_w.repeat_interleave(n, 0),
                             (tip - robot.data.root_pos_w.unsqueeze(1)).reshape(-1, 3)).reshape(tip.shape)
    hip = torch.tensor(HIP_X, device=pos.device)
    return torch.clamp((rel[..., 0] - hip).abs() - tolerance, min=0.0).sum(dim=1)
