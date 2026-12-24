"""BAEKGU student policy on the robot computer: numpy only (no torch, no Isaac).

Rebuilds exactly what the simulator did each 20 ms policy step (export_policy.py records it):
    obs    = [base_ang_vel, projected_gravity, command, q - q0, qd, last raw action, sin/cos phase]
             (order, scales and clips read from policy.json; unknown terms are refused)
    raw    = MLP(obs)                                   ELU hidden layers, linear output
    target = clip(clip(q0 + scale * clamp(raw, +-raw_limit)) + reference trot(phase, command))
             (the simulator clips twice: Isaac Lab JointAction, then ResidualTrotAction; q0 is the
              action term's offset, which can differ from the observation default pose)
The phase clock is time since the controller started (episode time in simulation).
Inputs: body angular velocity (rad/s, body frame) and gravity direction (unit, body frame) from
the IMU; joint angles and speeds from the servos (servo_map.ServoMap.to_joints); the command.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np


class StudentPolicy:
    def __init__(self, folder):
        folder = Path(folder)
        self.meta = json.loads((folder / "policy.json").read_text())
        w = np.load(folder / "policy.npz")
        n = len([k for k in w.files if k.startswith("W")])
        self.layers = [(w[f"W{i}"].astype(np.float64), w[f"b{i}"].astype(np.float64)) for i in range(n)]
        self.norm = (w["obs_mean"], w["obs_std"]) if "obs_mean" in w.files else None
        m = self.meta
        self.obs_names = m["obs_joint_names"]
        self.act_names = m["action_joint_names"]
        self.q0_obs = np.array(m["obs_default_joint_pos"])
        self.q0 = np.array(m["default_joint_pos"])
        self.clip = None if m["clip"] is None else np.array(m["clip"])
        tr = m["trot"]
        self.legs = tr["legs"]
        self.thigh_idx = [self.act_names.index(f"{l}_thigh") for l in self.legs]
        self.shin_idx = [self.act_names.index(f"{l}_shin") for l in self.legs]
        self.obs_dim = sum(t["dim"] for t in m["obs_terms"])
        if self.layers[0][0].shape[1] != self.obs_dim:
            raise ValueError(f"policy input {self.layers[0][0].shape[1]} != observation {self.obs_dim}")
        self.reset()

    def reset(self):
        self.last_raw = np.zeros(len(self.act_names))

    # --- pieces, each mirrors one simulator function ---
    def phase(self, t):
        return (t / self.meta["trot"]["period"]) % 1.0

    def moving(self, cmd):
        return (math.hypot(cmd[0], cmd[1]) + abs(cmd[2])) > self.meta["trot"]["stand_cmd"]

    def ref_offsets(self, t, cmd):
        """gait_prior._ref_offsets: thigh and shin offsets, legs in trot order (lf, rb, rf, lb)."""
        tr = self.meta["trot"]
        s = (self.phase(t) + np.array([0.0, 0.0, 0.5, 0.5])) % 1.0
        stance = s < 0.5
        u = np.where(stance, s / 0.5, (s - 0.5) / 0.5)
        sweep = np.where(stance, 2 * u - 1, 1 - 2 * u)
        a = float(np.clip(tr["thigh_swing"] * cmd[0] / 0.30, -tr["max_amp"], tr["max_amp"]))
        lift = np.where(stance, 0.0, np.sin(math.pi * u)) * tr["shin_lift"]
        mv = 1.0 if self.moving(cmd) else 0.0
        return a * sweep * mv, -lift * mv

    def observation(self, ang_vel, gravity, cmd, q, qd, t):
        """q, qd: arrays in obs_joint_names order (simulator joint order)."""
        p = 2 * math.pi * self.phase(t)
        parts = {"base_ang_vel": np.asarray(ang_vel, float), "projected_gravity": np.asarray(gravity, float),
                 "velocity_commands": np.asarray(cmd, float), "joint_pos": np.asarray(q, float) - self.q0_obs,
                 "joint_vel": np.asarray(qd, float), "actions": self.last_raw,
                 "gait_phase": np.array([math.sin(p), math.cos(p)])}
        out = []
        for term in self.meta["obs_terms"]:
            if term["name"] not in parts:
                raise ValueError(f"observation term {term['name']} not supported on the robot")
            v = parts[term["name"]].copy()
            if len(v) != term["dim"]:
                raise ValueError(f"{term['name']}: got {len(v)} values, policy expects {term['dim']}")
            if term["scale"] is not None:
                v = v * np.asarray(term["scale"])
            if term["clip"] is not None:
                v = np.clip(v, *term["clip"])
            out.append(v)
        return np.concatenate(out)

    def mlp(self, obs):
        x = obs if self.norm is None else (obs - self.norm[0]) / (self.norm[1] + 1e-8)
        for i, (W, b) in enumerate(self.layers):
            x = W @ x + b
            if i < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))   # ELU
        return x

    def targets(self, raw, t, cmd):
        """ResidualTrotAction.process_actions: joint targets in action_joint_names order."""
        m = self.meta
        p = self.q0 + m["action_scale"] * np.clip(raw, -m["raw_limit"], m["raw_limit"])
        if self.clip is not None:   # Isaac Lab JointAction.process_actions clips here too (before the trot offsets)
            p = np.clip(p, self.clip[:, 0], self.clip[:, 1])
        th, sh = self.ref_offsets(t, cmd)
        p[self.thigh_idx] += th
        p[self.shin_idx] += sh
        if self.clip is not None:
            p = np.clip(p, self.clip[:, 0], self.clip[:, 1])
        return p

    def step(self, ang_vel, gravity, cmd, q, qd, t):
        """One 20 ms control step. Returns (targets in action order, raw action)."""
        obs = self.observation(ang_vel, gravity, cmd, q, qd, t)
        raw = self.mlp(obs)
        tgt = self.targets(raw, t, cmd)
        self.last_raw = raw
        return tgt, raw
