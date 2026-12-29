"""The formation task itself: reference path, messages, observations, rewards, scores. torch only, no simulator.

swarm_env.py feeds it from Isaac Lab, kinematic.py from a point model on the CPU, so both train and score the same task.

Robot 0 follows a moving reference; robot i keeps `gap` metres behind robot i-1. Every 0.1 s each robot sends its pose
and speed to its neighbour. Messages can be lost; a robot whose last message is `timeout` old is stopped by a rule that
sits outside the controller, so the hand-written rule and the learned policy have the same stop.

Poses are the simulator's true ones plus noise. There is no localisation here: not SLAM, not odometry, not a sensor.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import torch

NAMES = ("baekgu", "hwanggu", "heukgu", "geomgu")
OBS_DIM = 17
LOW, HIGH = (-0.2, -0.15, -0.8), (0.3, 0.15, 0.8)       # vx, vy (m/s), yaw rate (rad/s): the commands the walking policy was tested with


@dataclass
class TaskCfg:
    robots: int = 2
    dt: float = 0.1
    seconds: float = 30.0
    gap: float = 0.8                     # m between body centres
    timeout: float = 0.3                 # s without a message before the robot is stopped
    drop: float = 0.1                    # chance that one message is lost
    outage: float = 0.004                # chance per step that a robot hears nothing for 0.5-1.5 s
    pos_noise: float = 0.02              # m, uniform +-
    yaw_noise: float = 0.03              # rad, uniform +-
    ref_speed: tuple = (0.05, 0.15)      # m/s; the walking policy reaches about 0.2
    ref_yaw_rate: float = 0.2            # rad/s, uniform +-
    ref_stop: float = 0.2                # chance that a 5 s piece of the path is a stop
    half_size: tuple = (0.20, 0.13)      # m, box around body and legs (standing model: 0.19 x 0.09, plus room for stepping)
    settle: float = 5.0                  # s at the start that are not scored
    max_rmse: float = 0.20               # m, gate G08 for the distance between neighbours
    max_creep: float = 0.15              # m a robot may still move once it was told to stop for lack of messages
    loss_at: float | None = None         # evaluation only: from this second on nobody hears anything


def wrap(a):
    return torch.remainder(a + math.pi, 2 * math.pi) - math.pi


def to_body(v, yaw):
    """World vector (..., 2) in the frame of a body with this yaw (...)."""
    c, s = torch.cos(yaw), torch.sin(yaw)
    return torch.stack([c * v[..., 0] + s * v[..., 1], -s * v[..., 0] + c * v[..., 1]], -1)


def to_world(v, yaw):
    return to_body(v, -yaw)


def clearance(a, b, half):
    """Gap (m) between two boxes with poses a, b (..., 3); below 0 they overlap. Never more than the true gap."""
    d, best = b[..., :2] - a[..., :2], None
    for yaw in (a[..., 2], b[..., 2]):
        for turn in (0.0, math.pi / 2):
            ax = torch.stack([torch.cos(yaw + turn), torch.sin(yaw + turn)], -1)
            reach = 0.0
            for p in (a, b):
                rel = yaw + turn - p[..., 2]
                reach = reach + half[0] * torch.cos(rel).abs() + half[1] * torch.sin(rel).abs()
            sep = (d * ax).sum(-1).abs() - reach
            best = sep if best is None else torch.maximum(best, sep)
    return best


class SwarmTask:
    """n worlds with R robots each. Call order: command(), simulate 0.1 s, advance(), reset() for finished worlds, observe()."""

    def __init__(self, cfg: TaskCfg, n: int, device="cpu"):
        self.cfg, self.n, self.device = cfg, n, device
        if not 2 <= cfg.robots <= len(NAMES):
            raise ValueError(f"2 to {len(NAMES)} robots")
        R, z = cfg.robots, lambda *s: torch.zeros(n, *s, device=device)
        self.names = NAMES[:R]
        self.low, self.high = torch.tensor(LOW, device=device), torch.tensor(HIGH, device=device)
        self.neighbour = [1] + list(range(R - 1))                # whom each robot hears
        self.pose, self.vel = z(R, 3), z(R, 3)                   # x, y, yaw in the world; vx, vy, yaw rate in the body
        self.heard = z(R, 6)                                     # last message: x, y, yaw, vx, vy, yaw rate of the neighbour
        self.age, self.outage = z(R), z(R)                       # s
        self.ref, self.ref_v, self.ref_left = z(3), z(2), z()
        self.cmd, self.last_cmd, self.action, self.last_action = z(R, 3), z(R, 3), z(R, 3), z(R, 3)
        self.t = z()
        self.sums = {k: z() for k in ("n", "gap_sq", "ref_sq", "side_sq")}
        self.min_clear, self.stop_time = z() + 9.0, z() - 1.0
        self.at_stop = z(R, 2)
        self.finished = []                                       # one dict per finished world

    # --- start of an episode
    def start_poses(self, ids):
        """(k, R, 3) poses relative to the middle of the world, close to the formation."""
        c, k = self.cfg, len(ids)
        p = torch.zeros(k, c.robots, 3, device=self.device)
        p[..., 0] = -c.gap * torch.arange(c.robots, device=self.device)
        rnd = 2 * torch.rand(k, c.robots, 3, device=self.device) - 1
        return p + rnd * torch.tensor([0.12, 0.12, 0.25], device=self.device)

    def reset(self, ids, pose):
        self.pose[ids], self.vel[ids] = pose, 0.0
        self.ref[ids] = pose[:, 0]
        self.ref_v[ids], self.ref_left[ids] = 0.0, 2.0           # stand for two seconds
        for x in (self.age, self.outage, self.cmd, self.last_cmd, self.action, self.last_action, self.t, self.at_stop, *self.sums.values()):
            x[ids] = 0.0
        self.min_clear[ids], self.stop_time[ids] = 9.0, -1.0
        self.heard[ids] = torch.cat([self.pose, self.vel], -1)[ids][:, self.neighbour]

    # --- one step
    def stale(self):
        return self.age >= self.cfg.timeout - 1e-6

    def command(self, action):
        """(n, R, 3) actions, about -1..1 -> velocity commands. A robot without fresh messages gets zero."""
        self.last_action, self.action = self.action, action.clamp(-1.5, 1.5)
        self.last_cmd = self.cmd
        cmd = torch.maximum(torch.minimum(self.action * self.high, self.high), self.low)
        self.cmd = torch.where(self.stale().unsqueeze(-1), torch.zeros_like(cmd), cmd)
        return self.cmd

    def _slots(self, lead):
        """Where each robot should be: the reference, or `gap` behind the pose in lead (n, R, 3)."""
        back = torch.tensor([-self.cfg.gap, 0.0], device=self.device).expand(self.n, self.cfg.robots, 2)
        slot = torch.cat([lead[..., :2] + to_world(back, lead[..., 2]), lead[..., 2:3]], -1)
        slot[:, 0] = self.ref
        return slot

    def advance(self, pose, vel, fallen):
        """Take over what the simulator did in 0.1 s. fallen: (n, R) bool. Returns (reward (n, R), failed (n,), timeout (n,))."""
        c = self.cfg
        self.pose, self.vel, self.t = pose.clone(), vel.clone(), self.t + c.dt
        self._move_reference()
        self._send()
        slot = self._slots(pose[:, self.neighbour])
        err = to_body(slot[..., :2] - pose[..., :2], pose[..., 2])
        dist = err.norm(dim=-1)
        clear = torch.stack([clearance(pose[:, i], pose[:, j], c.half_size) for i in range(c.robots) for j in range(i)], -1)
        crash, down = (clear <= 0).any(-1), fallen.any(-1)
        failed = crash | down
        over = self.t >= c.seconds - 1e-6

        near = ((0.25 - clear.min(-1).values).clamp(min=0) / 0.25).unsqueeze(-1)
        own = torch.exp(-(dist / 0.25) ** 2) + 0.3 * torch.exp(-dist) + 0.2 * torch.exp(-(wrap(slot[..., 2] - pose[..., 2]) / 0.4) ** 2)
        reward = 0.5 * own + 0.5 * own.mean(-1, keepdim=True) - near
        reward = reward - 0.05 * ((self.action - self.last_action) ** 2).sum(-1) - 0.2 * (self.action.abs() - 1).clamp(min=0).sum(-1)
        reward = c.dt * reward - 5.0 * failed.unsqueeze(-1).float()

        self._score(dist, clear, slot, err)
        done = (failed | over).nonzero().flatten()
        if len(done):
            self._finish(done, crash, fallen)
        return reward, failed, over & ~failed

    def _move_reference(self):
        c, k = self.cfg, self.n
        self.ref_left -= c.dt
        new = self.ref_left <= 1e-6
        u = torch.rand(k, 3, device=self.device)
        v = c.ref_speed[0] + u[:, 0] * (c.ref_speed[1] - c.ref_speed[0])
        go = (u[:, 2] >= c.ref_stop).float()
        self.ref_v = torch.where(new.unsqueeze(-1), torch.stack([v * go, (2 * u[:, 1] - 1) * c.ref_yaw_rate * go], -1), self.ref_v)
        self.ref_left = torch.where(new, torch.full_like(self.ref_left, 5.0), self.ref_left)
        # it waits when robot 0 is far behind, so that a stopped team is not left alone
        wait = (self.ref[:, :2] - self.pose[:, 0, :2]).norm(dim=-1) < 0.4
        v, w = self.ref_v[:, 0] * wait, self.ref_v[:, 1] * wait
        yaw = self.ref[:, 2]
        self.ref = self.ref + c.dt * torch.stack([v * torch.cos(yaw), v * torch.sin(yaw), w], -1)

    def _send(self):
        c, shape = self.cfg, (self.n, self.cfg.robots)
        rand = lambda: torch.rand(shape, device=self.device)  # noqa: E731
        start = rand() < c.outage
        self.outage = torch.where(start, 0.5 + rand(), (self.outage - c.dt).clamp(min=0))
        lost = (rand() < c.drop) | (self.outage > 0)
        if c.loss_at is not None:
            lost = lost | (self.t >= c.loss_at - 1e-6).unsqueeze(-1)
        msg = torch.cat([self.pose, self.vel], -1)[:, self.neighbour]
        self.heard = torch.where(lost.unsqueeze(-1), self.heard, msg)
        self.age = torch.where(lost, self.age + c.dt, torch.zeros_like(self.age))

    def observe(self):
        """(n, R, OBS_DIM): only what a robot could know from its own pose estimate and the last message."""
        c = self.cfg
        noise = torch.tensor([c.pos_noise, c.pos_noise, c.yaw_noise], device=self.device)
        me = self.pose + noise * (2 * torch.rand_like(self.pose) - 1)
        lead = self.heard[..., :3] + noise * (2 * torch.rand_like(self.pose) - 1)
        slot = self._slots(lead)
        lead_v = to_world(self.heard[..., 3:5], lead[..., 2])
        lead_w = self.heard[..., 5:6].clone()
        lead_v[:, 0] = to_world(torch.stack([self.ref_v[:, 0], torch.zeros_like(self.t)], -1), self.ref[:, 2])
        lead_w[:, 0] = self.ref_v[:, 1:2]
        turn = wrap(slot[..., 2] - me[..., 2])
        return torch.cat([
            to_body(slot[..., :2] - me[..., :2], me[..., 2]).clamp(-2, 2),              # 0:2   way to the slot
            torch.sin(turn).unsqueeze(-1), torch.cos(turn).unsqueeze(-1),               # 2:4   turn to the slot
            to_body(lead_v, me[..., 2]), lead_w,                                        # 4:7   speed of the slot
            to_body(self.heard[..., :2] - me[..., :2], me[..., 2]).clamp(-3, 3),        # 7:9   way to the neighbour
            self.vel,                                                                   # 9:12  own speed
            self.age.clamp(max=1.0).unsqueeze(-1), self.stale().float().unsqueeze(-1),  # 12:14 message age, stopped
            self.cmd / self.high], -1)                                                  # 14:17 last command

    # --- scores
    def _score(self, dist, clear, slot, err):
        c = self.cfg
        before = torch.ones_like(self.t) if c.loss_at is None else (self.t < c.loss_at).float()
        on = (self.t > c.settle).float() * before
        gaps = torch.stack([(self.pose[:, i, :2] - self.pose[:, i - 1, :2]).norm(dim=-1) for i in range(1, c.robots)], -1)
        self.sums["n"] += on
        self.sums["gap_sq"] += on * ((gaps - c.gap) ** 2).mean(-1)
        self.sums["ref_sq"] += on * dist[:, 0] ** 2
        self.sums["side_sq"] += on * (dist[:, 1:] ** 2).mean(-1)
        self.min_clear = torch.minimum(self.min_clear, clear.min(-1).values)
        if c.loss_at is not None:
            # age just reached the timeout: the next command is zero
            now = (self.t >= c.loss_at - 1e-6) & self.stale().all(-1) & (self.stop_time < 0)
            self.stop_time = torch.where(now, self.t - c.loss_at + c.dt, self.stop_time)     # message due at loss_at was the first one lost
            self.at_stop = torch.where(now.view(-1, 1, 1), self.pose[..., :2], self.at_stop)

    def _finish(self, ids, crash, fallen):
        n = self.sums["n"].clamp(min=1)
        rms = {k: (self.sums[k + "_sq"] / n).sqrt() for k in ("gap", "ref", "side")}
        moved = (self.pose[..., :2] - self.at_stop).norm(dim=-1).max(-1).values
        for i in ids.tolist():
            stopped = float(self.stop_time[i]) >= 0                 # not if the episode ended before the stop
            self.finished.append(dict(
                world=i, seconds=round(float(self.t[i]), 2), fall=bool(fallen[i].any()), collision=bool(crash[i]),
                who=[self.names[k] for k in fallen[i].nonzero().flatten().tolist()],
                told=[[round(x, 2) for x in self.cmd[i, k].tolist()] for k in fallen[i].nonzero().flatten().tolist()],
                gap_rmse=float(rms["gap"][i]), slot_rmse=float(rms["side"][i]), leader_rmse=float(rms["ref"][i]),
                min_clearance=float(self.min_clear[i]), stop_time=float(self.stop_time[i]), moved_after_stop=float(moved[i]) if stopped else None))


def success(row, cfg):
    """A whole episode without fall or collision, distance RMSE within the gate."""
    return not row["fall"] and not row["collision"] and row["seconds"] >= cfg.seconds - 1e-3 and row["gap_rmse"] <= cfg.max_rmse


def safe_stop(row, cfg):
    """Total message loss: every robot was told to stop in time, stayed there, and nobody fell or touched another."""
    return not row["fall"] and not row["collision"] and row["seconds"] >= cfg.seconds - 1e-3 and (
        0 <= row["stop_time"] <= cfg.timeout + 1e-3 and row["moved_after_stop"] <= cfg.max_creep)


REACHED = (0.67, 0.73, 0.68)         # share of the command that mjlab policy 4 reached in Isaac Lab (2026-12-29, 3 x 64 robots)


def rule(obs, pull=0.8, turn_pull=1.0, swing=0.0, feed=1.0):
    """Hand-written controller on the same observation: speed of the slot plus a pull towards it. Returns actions.

    Gains are numbers, or tensors (n, 1) to give every world its own.
    feed: share of the slot's speed that is passed on. swing: m, the slot lies this far behind the neighbour and moves sideways when that one turns."""
    err, turn = obs[..., 0:2], torch.atan2(obs[..., 2], obs[..., 3])
    pull, turn_pull, swing, feed = (torch.as_tensor(x, dtype=obs.dtype, device=obs.device) for x in (pull, turn_pull, swing, feed))
    side = torch.zeros_like(err)
    side[:, 1:, 1] = -swing * obs[:, 1:, 6]         # not for robot 0: its slot is the reference itself
    v = feed.unsqueeze(-1) * (obs[..., 4:6] + to_world(side, turn)) + pull.unsqueeze(-1) * err        # side: the neighbour's frame into mine
    w = feed * obs[..., 6] + turn_pull * turn
    return torch.cat([v, w.unsqueeze(-1)], -1) / torch.tensor(HIGH, device=obs.device)


def rule_tuned(obs):
    """Good for point robots, worse than rule() for walking ones (README section 4). The best of a small search with 3 point robots (seed 11, 200 worlds; pull 0.5-2.5, turn 0.25-2, swing 0-0.8), pull one step lower."""
    return rule(obs, pull=1.8, turn_pull=0.25, swing=0.8)


def first_episodes(rows, n):
    """The first finished episode of every world. Later ones would favour worlds that end early."""
    seen = {}
    for r in rows:
        seen.setdefault(r["world"], r)
    return [seen[i] for i in sorted(seen) if i < n]


def report(name, rows, cfg):
    """Print one line and return it as a dict."""
    n = len(rows)
    ok = sum((safe_stop if cfg.loss_at is not None else success)(r, cfg) for r in rows)
    q = lambda k: sorted(r[k] for r in rows)  # noqa: E731
    out = dict(case=name, episodes=n, ok=ok, falls=sum(r["fall"] for r in rows), collisions=sum(r["collision"] for r in rows),
               gap_rmse_median=q("gap_rmse")[n // 2], gap_rmse_max=q("gap_rmse")[-1], slot_rmse_median=q("slot_rmse")[n // 2],
               leader_rmse_median=q("leader_rmse")[n // 2], min_clearance=q("min_clearance")[0])
    if cfg.loss_at is not None:
        stopped = [r for r in rows if r["moved_after_stop"] is not None]
        moved = sorted(r["moved_after_stop"] for r in stopped) or [float("nan")]
        out.update(reached_stop=len(stopped), stop_time_max=q("stop_time")[-1], moved_after_stop_median=moved[len(moved) // 2],
                   moved_after_stop_max=moved[-1], failed_after_stop=sum(r["fall"] or r["collision"] for r in stopped))
    print(f"{name:22s} ok {ok}/{n}  falls {out['falls']}  collisions {out['collisions']}  "
          f"gap RMSE median {out['gap_rmse_median']:.3f} max {out['gap_rmse_max']:.3f} m  slot {out['slot_rmse_median']:.3f} m  "
          f"leader {out['leader_rmse_median']:.3f} m  smallest clearance {out['min_clearance']:+.3f} m"
          + (f"  stop after {out['stop_time_max']:.1f} s in {out['reached_stop']}, then moved median {out['moved_after_stop_median']:.3f} "
             f"max {out['moved_after_stop_max']:.3f} m, {out['failed_after_stop']} fell or collided after it" if cfg.loss_at is not None else ""), flush=True)
    return out
