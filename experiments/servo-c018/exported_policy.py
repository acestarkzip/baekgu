"""An exported policy (policy.json + policy.npz) for many robots at once, for eval_walk_load.py --policy. torch only.

The same sums as robot/deploy/policy_runtime.py; test_exported_policy.py compares the two. The action term of the
environment adds the pose, the limits and the trot reference, so set_action() makes it do that as the export says.
"""
import json
import math
from pathlib import Path

import torch

NOISE = dict(base_ang_vel=0.2, projected_gravity=0.05, joint_pos=0.01, joint_vel=1.5)      # Isaac Lab velocity task, uniform +-


class BatchPolicy:
    def __init__(self, folder, n, device="cpu"):
        import numpy as np
        self.meta = m = json.loads((Path(folder) / "policy.json").read_text())
        w = np.load(Path(folder) / "policy.npz")
        t = lambda x: torch.tensor(np.asarray(x), dtype=torch.float32, device=device)  # noqa: E731
        self.layers = [(t(w[f"W{i}"]), t(w[f"b{i}"])) for i in range(len([k for k in w.files if k.startswith("W")]))]
        self.norm = (t(w["obs_mean"]), t(w["obs_std"])) if "obs_mean" in w.files else None
        self.q0 = t(m["obs_default_joint_pos"])
        self.last = torch.zeros(n, len(m["action_joint_names"]), device=device)
        if any(x["scale"] is not None or x["clip"] is not None for x in m["obs_terms"]):
            raise ValueError("scaled or clipped observations are not supported here")

    def reset(self, done):
        self.last[done] = 0.0

    def act(self, ang_vel, gravity, cmd, q, qd, t, noise=False):
        """q, qd in obs_joint_names order, t = seconds since each robot started. Returns raw actions, action_joint_names order."""
        self.last = self.net(self.observe(ang_vel, gravity, cmd, q, qd, t, noise))
        return self.last

    def observe(self, ang_vel, gravity, cmd, q, qd, t, noise=False):
        p = 2 * math.pi * ((t / self.meta["trot"]["period"]) % 1.0)
        parts = dict(base_ang_vel=ang_vel, projected_gravity=gravity, velocity_commands=cmd, joint_pos=q - self.q0, joint_vel=qd,
                     actions=self.last, gait_phase=torch.stack([torch.sin(p), torch.cos(p)], dim=1))
        return torch.cat([parts[o["name"]] + (NOISE.get(o["name"], 0.0) * (2 * torch.rand_like(parts[o["name"]]) - 1) if noise else 0.0)
                          for o in self.meta["obs_terms"]], dim=1)

    def net(self, x):
        if self.norm is not None:
            x = (x - self.norm[0]) / (self.norm[1] + 1e-8)
        for i, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if i < len(self.layers) - 1:
                x = torch.nn.functional.elu(x)
        return x


def set_action(meta, cfg, gait_prior):
    """Make the environment's trot action term (gait_prior.ResidualTrotAction) add what this policy was exported with."""
    tr = meta["trot"]
    gait_prior.THIGH_SWING, gait_prior.SHIN_LIFT = tr["thigh_swing"], tr["shin_lift"]       # both 0: the policy makes the gait
    cfg.period, cfg.raw_limit, cfg.scale = tr["period"], meta["raw_limit"], meta["action_scale"]
    cfg.use_default_offset, cfg.offset = False, dict(zip(meta["action_joint_names"], meta["default_joint_pos"]))
