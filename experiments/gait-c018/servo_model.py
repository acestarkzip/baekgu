"""BAEKGU servo model for training: STS3215-C018 limits seen through the knee linkage.

Copied to isaac_lab/servo_model.py by apply_servo_d2.py, next to gait_prior.py.

The knee servo sits on the body and drives the knee through a linkage, so per leg
(virtual work, J = [[1, 0], [a, b]], a = dm/dthigh, b = dm/dknee from the linkage CSV):
    knee servo   torque = tau_knee / b             speed = a * qd_thigh + b * qd_knee
    thigh servo  torque = tau_thigh - a * tau_knee / b   speed = qd_thigh
Isaac Lab implicit actuators only clip each joint on its own, so before every physics step
this sets per-env, per-joint effort limits that keep both servos inside a linear
torque-speed curve  S(w) = stall * max(1 - |w| / vmax, floor):
    knee joint   |tau_knee|  <= |b| * S(w_knee_servo)
    thigh joint  |tau_thigh| <= S(qd_thigh) - |a| * |tau_knee_prev| / |b|   (>= floor * stall)
    shoulder     |tau|       <= S(qd_shoulder)
The thigh bound is conservative (symmetric, uses last step's knee torque). Simulation model
only: real torque-speed curve, heating and linkage zero/sign are unmeasured.

Optional reality-gap randomization (all off by default; apply_robust.py turns it on), resampled
per env at every episode reset:
    delay_steps     hold each target for k in [0, delay_steps] policy steps (bus/compute latency)
    strength_range  per env and joint, servo torque x U(1 - s, 1 + s) (unit-to-unit, voltage)
    offset_range    per env and joint, target + U(-o, o) rad (zero calibration error)

Servo motion profile (DRAFT 2026-12-22, off by default; from unloaded hardware measurements,
experiments/servo-arrival/README.md): the STS3215 does not jump to a new goal. After ~0.03 s of pure
delay it moves along a trapezoid profile: acceleration capped by register 85 (factory 50 ->
~8.7 rad/s^2; 150 -> ~19.5 rad/s^2 measured on ID 2) and speed capped near 5.0 rad/s (register 84).
    delay_min_steps     lower end of the per-episode delay (measured ~0.03 s = 1.5 policy steps)
    accel_limit         rad/s^2 of the internal setpoint (0 = off: the PD sees the raw target)
    accel_range         per env and joint, accel_limit x U(1 - r, 1 + r)
    profile_vmax        rad/s cap of the internal setpoint
    profile_linkage     True: the knee SERVO has these limits and the knee joint follows through the linkage
                        (off by default = as trained and evaluated until 2026-12-23: the limits act on the knee
                        joint itself, which lets the 0.5 s trot lift the knee higher than the servo could)
The PD then tracks the setpoint, so torque-speed limits above still apply on top. NOT modelled: the rotor inertia
(armature) is set per joint, but the knee rotor also turns when only the thigh moves.
"""
from __future__ import annotations

import csv
from pathlib import Path

import torch

from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from .gait_prior import ResidualTrotAction, ResidualTrotActionCfg

LEGS = ("lf", "rf", "lb", "rb")
DEFAULT_CSV = str(Path(__file__).with_name("linkage_D2.csv"))
_CACHE = {}


def load_grid(path, device):
    key = (path, str(device))
    if key not in _CACHE:
        rows = list(csv.DictReader(open(path)))
        th = sorted({float(r["q_thigh_rad"]) for r in rows})
        kn = sorted({float(r["q_knee_rad"]) for r in rows})
        A = torch.zeros(len(th), len(kn))
        B = torch.zeros(len(th), len(kn))
        for r in rows:
            i, j = th.index(float(r["q_thigh_rad"])), kn.index(float(r["q_knee_rad"]))
            A[i, j], B[i, j] = float(r["dm_dthigh"]), float(r["dm_dknee"])
        if (B.abs() < 1e-3).any():
            raise ValueError(f"{path}: dm_dknee near zero (singular) in the grid")
        _CACHE[key] = (th[0], (th[-1] - th[0]) / (len(th) - 1), len(th),
                       kn[0], (kn[-1] - kn[0]) / (len(kn) - 1), len(kn), A.to(device), B.to(device))
    return _CACHE[key]


def lookup(grid, qt, qk):
    """Nearest grid point, clamped to the grid edge (training only; the eval counts out-of-grid as stall)."""
    t0, dt, nt, k0, dk, nk, A, B = grid
    i = ((qt - t0) / dt).round().long().clamp(0, nt - 1)
    j = ((qk - k0) / dk).round().long().clamp(0, nk - 1)
    return A[i, j], B[i, j]


def profile_step(sp, spv, target, accel, vmax, dt):
    """One physics step of a trapezoid setpoint follower (pure torch, unit-tested).
    Accelerates at <= accel toward target, cruises at <= vmax, brakes so it stops at the target.
    The speed never changes by more than accel * dt, also when the target moves: it lands on the
    target only if it can stop there within this step, otherwise it passes and comes back.
    (Until 2026-12-23 it stopped dead on reaching a moving target: up to 30x the limit.)"""
    e, dv = target - sp, accel * dt
    v_des = torch.sign(e) * torch.minimum(torch.sqrt((0.5 * dv) ** 2 + 2.0 * accel * e.abs()) - 0.5 * dv,
                                          torch.full_like(e, vmax))
    v = spv + torch.maximum(torch.minimum(v_des - spv, dv), -dv)
    nxt = sp + v * dt
    land = ((target - nxt) * e <= 0) & (spv.abs() <= dv)
    return torch.where(land, target, nxt), torch.where(land, torch.zeros_like(v), v)


def profile_step_linked(sp, spv, target, accel, vmax, dt, ti, ki, a, b):
    """profile_step with the knee limits on the servo side. sp, target: joint angles (n, joints); spv: setpoint speed,
    in servo rad/s for the knee columns; a = dm/dthigh, b = dm/dknee at the setpoint (n, legs). The remaining move is
    converted with these slopes, limited, and converted back, so it ends exactly on the joint target."""
    e = target - sp
    e[:, ki] = a * e[:, ti] + b * e[:, ki]
    d, v = profile_step(torch.zeros_like(e), spv, e, accel, vmax, dt)
    d[:, ki] = (d[:, ki] - a * d[:, ti]) / b
    return sp + d, v


def leg_indices(names):
    return ([names.index(f"{l}_shoulder") for l in LEGS], [names.index(f"{l}_thigh") for l in LEGS],
            [names.index(f"{l}_shin") for l in LEGS])


class ServoLimitedTrotAction(ResidualTrotAction):
    """ResidualTrotAction + per-step servo torque-speed limits through the linkage."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        a = self._asset
        self._si, self._ti, self._ki = leg_indices(list(a.joint_names))
        self._grid = load_grid(cfg.linkage_csv, a.device)
        n, j = a.num_instances, a.num_joints
        self._lim = torch.full((n, j), cfg.stall, device=a.device)
        self._calls = 0
        self._strength = torch.ones(n, j, device=a.device)
        # NOT self._offset: that is JointAction's stance offset (use_default_offset / offset). Overwriting it
        # (bug until 2026-12-22) made the stance 0 and added the zero error twice.
        self._zero_err = torch.zeros(n, self.action_dim, device=a.device)
        self._delay = torch.zeros(n, dtype=torch.long, device=a.device)
        self._hist = None                       # (delay_steps + 1, n, action_dim), newest first
        self._fresh = torch.ones(n, dtype=torch.bool, device=a.device)
        self._sp = None                         # profile setpoint (n, action_dim), None until first use
        self._spv = torch.zeros(n, self.action_dim, device=a.device)
        self._accel = torch.full((n, self.action_dim), max(cfg.accel_limit, 1e-6), device=a.device)
        self._sp_reset = torch.ones(n, dtype=torch.bool, device=a.device)
        _, self._ati, self._aki = leg_indices(list(self._joint_names))       # thigh, knee columns of the action

    def reset(self, env_ids=None):
        super().reset(env_ids)
        c, dev = self.cfg, self._asset.device
        ids = torch.arange(self.num_envs, device=dev) if env_ids is None else torch.as_tensor(env_ids, device=dev)
        if ids.numel() == 0:
            return
        if c.strength_range > 0:
            self._strength[ids] = 1.0 + c.strength_range * (2 * torch.rand(len(ids), self._strength.shape[1], device=dev) - 1)
        if c.offset_range > 0:
            self._zero_err[ids] = c.offset_range * (2 * torch.rand(len(ids), self.action_dim, device=dev) - 1)
        if c.delay_steps > 0:
            self._delay[ids] = torch.randint(min(c.delay_min_steps, c.delay_steps), c.delay_steps + 1, (len(ids),), device=dev)
        if c.accel_limit > 0:
            r = c.accel_range * (2 * torch.rand(len(ids), self.action_dim, device=dev) - 1)
            self._accel[ids] = c.accel_limit * (1.0 + r)
            self._spv[ids] = 0.0
            self._sp_reset[ids] = True
        self._fresh[ids] = True

    def process_actions(self, actions):
        super().process_actions(actions)
        c = self.cfg
        if c.offset_range <= 0 and c.delay_steps <= 0:
            return
        p = self._processed_actions + self._zero_err
        if c.delay_steps > 0:
            if self._hist is None:
                self._hist = p.unsqueeze(0).repeat(c.delay_steps + 1, 1, 1)
            self._hist = torch.roll(self._hist, 1, dims=0)
            self._hist[0] = p
            f = self._fresh
            if f.any():                         # new episode: no stale targets from the last one
                self._hist[:, f] = p[f]
            p = self._hist[self._delay, torch.arange(p.shape[0], device=p.device)]
        self._fresh[:] = False
        self._processed_actions = p

    def _servo_torque(self, w, joints):
        c = self.cfg
        return c.stall * self._strength[:, joints] * (1.0 - w.abs() / c.vmax).clamp(min=c.floor)

    def _update_limits(self):
        c, d = self.cfg, self._asset.data
        q, qd, tau = d.joint_pos, d.joint_vel, d.applied_torque
        ti, ki, si = self._ti, self._ki, self._si
        A, B = lookup(self._grid, q[:, ti], q[:, ki])
        w_knee = A * qd[:, ti] + B * qd[:, ki]
        lim = self._lim
        lim[:, ki] = B.abs() * self._servo_torque(w_knee, ki)
        knee_servo = tau[:, ki].abs() / B.abs()
        lim[:, ti] = torch.maximum(self._servo_torque(qd[:, ti], ti) - A.abs() * knee_servo,
                                   c.floor * c.stall * self._strength[:, ti])
        lim[:, si] = self._servo_torque(qd[:, si], si)
        self._asset.write_joint_effort_limit_to_sim(lim)
        for act in self._asset.actuators.values():  # keep applied_torque estimates consistent
            act.effort_limit[:] = lim[:, act.joint_indices]

    def apply_actions(self):
        if self._calls % self.cfg.update_every == 0:
            self._update_limits()
        self._calls += 1
        c = self.cfg
        if c.accel_limit <= 0:
            super().apply_actions()
            return
        q = self._asset.data.joint_pos[:, self._joint_ids]
        if self._sp is None:
            self._sp = q.clone()
        r = self._sp_reset
        if r.any():                             # new episode: start the profile where the joints are
            self._sp[r] = q[r]
            self._sp_reset[:] = False
        dt = self._env.physics_dt
        if c.profile_linkage:
            A, B = lookup(self._grid, self._sp[:, self._ati], self._sp[:, self._aki])
            self._sp, self._spv = profile_step_linked(self._sp, self._spv, self._processed_actions, self._accel,
                                                      c.profile_vmax, dt, self._ati, self._aki, A, B)
        else:
            self._sp, self._spv = profile_step(self._sp, self._spv, self._processed_actions, self._accel,
                                               c.profile_vmax, dt)
        self._asset.set_joint_position_target(self._sp, joint_ids=self._joint_ids)


@configclass
class ServoLimitedTrotActionCfg(ResidualTrotActionCfg):
    class_type: type = ServoLimitedTrotAction
    linkage_csv: str = DEFAULT_CSV
    stall: float = 2.94      # N·m, C018 at 12 V (datasheet)
    vmax: float = 4.71       # rad/s, no-load
    floor: float = 0.15      # fraction of stall kept at/above no-load speed (holding torque)
    update_every: int = 1    # physics steps between limit updates
    delay_steps: int = 0         # max target delay in policy steps (0 = off)
    strength_range: float = 0.0  # servo torque x U(1 - s, 1 + s) per env and joint (0 = off)
    offset_range: float = 0.0    # rad, target offset U(-o, o) per env and joint (0 = off)
    delay_min_steps: int = 0     # DRAFT: lower end of the delay range (1 = 20 ms; measured ~30 ms)
    accel_limit: float = 0.0     # DRAFT: rad/s^2 servo setpoint acceleration (0 = off; 8.7 @ reg85=50, 19.5 @ 150)
    accel_range: float = 0.0     # DRAFT: accel_limit x U(1 - r, 1 + r)
    profile_linkage: bool = False  # knee acceleration and speed caps on the servo side of the linkage
    profile_vmax: float = 5.0    # DRAFT: rad/s setpoint speed cap (measured 4.9-5.0 unloaded, register 84)


def servo_torques_l2(env, csv: str = DEFAULT_CSV, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
    """Sum of squared SERVO-side torques (shoulder, thigh servo, knee servo)."""
    a = env.scene[asset_cfg.name]
    si, ti, ki = leg_indices(list(a.joint_names))
    q, tau = a.data.joint_pos, a.data.applied_torque
    A, B = lookup(load_grid(csv, a.device), q[:, ti], q[:, ki])
    knee = tau[:, ki] / B
    thigh = tau[:, ti] - A * knee
    return (tau[:, si] ** 2).sum(dim=1) + (thigh ** 2).sum(dim=1) + (knee ** 2).sum(dim=1)
