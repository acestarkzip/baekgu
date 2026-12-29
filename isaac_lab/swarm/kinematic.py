"""The same task with point robots instead of simulated legs: runs on a CPU in minutes, needs torch only.

Each robot follows its velocity command with a delay and too slowly, by the amounts measured for mjlab policy 4 in Isaac Lab
(swarm_core.REACHED; until 2026-12-29 13:40 it was 0.80, 0.93, 0.90 from issue 155). It cannot fall, and there are no legs,
servos or contacts. Use it to find mistakes in the task and to try trainings; a result here is not a walking result.
"""
import torch

from .swarm_core import OBS_DIM, REACHED, SwarmTask, TaskCfg

GAIN, SPREAD, LAG = REACHED, 0.15, 0.3        # share of the command reached, +- per robot, seconds


class KinematicSwarm:
    """Looks like Isaac Lab's DirectMARLEnv to skrl."""

    def __init__(self, cfg: TaskCfg, num_envs: int, seed: int = 0, device="cpu"):
        import gymnasium as gym
        import numpy as np
        torch.manual_seed(seed)
        self.num_envs, self.device, self.unwrapped = num_envs, torch.device(device), self
        self.task = SwarmTask(cfg, num_envs, self.device)
        self.possible_agents = self.agents = list(self.task.names)
        self.num_agents = self.max_num_agents = cfg.robots
        box = lambda n: gym.spaces.Box(-np.inf, np.inf, (n,), np.float32)  # noqa: E731
        self.observation_spaces = {a: box(OBS_DIM) for a in self.agents}
        self.action_spaces = {a: box(3) for a in self.agents}
        self.state_space = box(OBS_DIM * cfg.robots)
        self.state_spaces = {a: self.state_space for a in self.agents}
        self.gain = torch.ones(num_envs, cfg.robots, 3, device=self.device)

    def _start(self, ids):
        self.task.reset(ids, self.task.start_poses(ids))
        u = 2 * torch.rand(len(ids), self.num_agents, 3, device=self.device) - 1
        self.gain[ids] = torch.tensor(GAIN, device=self.device) + SPREAD * u

    def _obs(self):
        self.obs = self.task.observe()
        return {a: self.obs[:, i] for i, a in enumerate(self.agents)}

    def reset(self):
        self._start(torch.arange(self.num_envs, device=self.device))
        return self._obs(), {}

    def state(self):
        return self.obs.flatten(1)

    def step(self, actions):
        t = self.task
        cmd = t.command(torch.stack([actions[a] for a in self.agents], 1))
        pose, vel, dt = t.pose.clone(), t.vel.clone(), t.cfg.dt / 10
        for _ in range(10):
            vel = vel + dt / LAG * (self.gain * cmd - vel)
            c, s = torch.cos(pose[..., 2]), torch.sin(pose[..., 2])
            pose = pose + dt * torch.stack([c * vel[..., 0] - s * vel[..., 1], s * vel[..., 0] + c * vel[..., 1], vel[..., 2]], -1)
        reward, failed, timeout = t.advance(pose, vel, torch.zeros_like(pose[..., 0], dtype=torch.bool))
        done = (failed | timeout).nonzero().flatten()
        if len(done):
            self._start(done)
        each = lambda x: {a: x for a in self.agents}  # noqa: E731
        return self._obs(), {a: reward[:, i] for i, a in enumerate(self.agents)}, each(failed), each(timeout), {}

    def close(self):
        pass
