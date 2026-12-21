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
