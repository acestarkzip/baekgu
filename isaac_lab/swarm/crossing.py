"""Three walking robots cross in Isaac Lab, steered by the C++ swarm controller and command guard of robot/. Simulation only.

    python isaac_lab/swarm/crossing.py build                             # makes libbaekgu_swarm.so, needs g++
    python isaac_lab/swarm/crossing.py point --num_envs 20               # CPU check with point robots, no Isaac Lab
    bash isaac_lab/swarm/run_crossing.sh                                 # build, 2 worlds, 64 worlds with both controllers, video

The robots are NOT unit 1: an older model with a policy that can walk sideways, which the controller needs. The unit 1 gait has
no sidestep and at most 0.05 m/s. The C++ code is called directly at 50 Hz: no ROS 2 nodes, delay or loss here. Poses are the
simulator's true ones.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import torch

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from swarm_core import OBS_DIM, REACHED, clearance  # noqa: E402  (not as a package: isaac_lab/__init__.py needs gymnasium)

LIB = Path(tempfile.gettempdir()) / "libbaekgu_swarm.so"
NAMES = ("baekgu", "hwanggu", "heukgu")
START = ((-1.4, -0.15), (0.0, -1.4), (1.4, 0.15))                # layout crossing3 of scenario_eval.cpp; all face +x
GOAL = ((1.4, -0.15), (0.0, 1.4), (-1.4, 0.15))
JITTER, NEAREST, TOLERANCE, HALF = 0.04, 0.6, 0.12, (0.20, 0.13)   # m; box as in swarm_core.TaskCfg
SETTLE = 1.0                                                     # s standing before the first command


def build(out=LIB):
    s, g = REPO / "robot/swarm_ros2", REPO / "robot/ros2/baekgu_safety"
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC", "-I", s / "include", "-I", g / "include", s / "experiments/c_api.cpp",
                    s / "src/controller.cpp", s / "src/brake_aware.cpp", g / "src/command_guard.cpp", "-o", out], check=True)
    return out


class CrossingTask:
    """Same calls as swarm_core.SwarmTask, so SwarmEnv can use it: command(), advance(), reset(), start_poses(), observe()."""

    def __init__(self, n, device="cpu", seconds=60.0, dt=0.02, margin=0.05, controller="brake", lib=LIB):
        self.n, self.device, self.seconds, self.dt, self.margin = n, device, seconds, dt, margin
        self.mode = {"brake": 0, "cbf": 1}[controller]
        self.lib = ctypes.CDLL(str(lib))
        d = ctypes.POINTER(ctypes.c_double)
        self.lib.baekgu_robots_new.restype = ctypes.c_void_p
        self.lib.baekgu_robots_new.argtypes = [ctypes.c_int]
        self.lib.baekgu_robot_reset.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.baekgu_swarm_step.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, d, d, d, ctypes.c_double, ctypes.c_double,
                                               ctypes.c_double, ctypes.c_int, d]
        self.robots = self.lib.baekgu_robots_new(3 * n)
        z = lambda *s: torch.zeros(n, *s, dtype=torch.float64)  # noqa: E731
        self.pose, self.vel, self.tilt = z(3, 3), z(3, 3), z(3, 2)        # vel in the body frame
        self.t, self.nearest, self.clear, self.stopped = z(), z() + 9, z() + 9, z()
        self.goal = (ctypes.c_double * 6)(*[x for g in GOAL for x in g])
        self.finished, self.trace = [], []

    def start_poses(self, ids):
        p = torch.zeros(len(ids), 3, 3)
        p[..., :2] = torch.tensor(START) + JITTER * (2 * torch.rand(len(ids), 3, 2) - 1)
        return p.to(self.device)

    def reset(self, ids, pose):
        for i in ids.tolist():
            for k in range(3):
                self.lib.baekgu_robot_reset(self.robots, 3 * i + k)
        ids = ids.cpu()
        self.pose[ids], self.vel[ids], self.tilt[ids] = pose.double().cpu(), 0.0, 0.0
        self.t[ids], self.nearest[ids], self.clear[ids], self.stopped[ids] = 0.0, 9.0, 9.0, 0.0

    def command(self, _action=None):
        """(n, 3, 3) body velocities the guards send. Actions are ignored: the C++ controller decides."""
        out, buf = torch.zeros(self.n, 3, 3), (ctypes.c_double * 9)()
        c, s = torch.cos(self.pose[..., 2]), torch.sin(self.pose[..., 2])
        vx, vy = self.vel[..., 0], self.vel[..., 1]
        state = torch.stack([*self.pose.unbind(-1), c * vx - s * vy, s * vx + c * vy], -1)
        for i in range(self.n):
            if self.t[i] < SETTLE:
                continue
            self.stopped[i] = max(float(self.stopped[i]), self.lib.baekgu_swarm_step(
                self.robots, 3 * i, 3, (ctypes.c_double * 15)(*state[i].flatten().tolist()), self.goal,
                (ctypes.c_double * 6)(*self.tilt[i].flatten().tolist()), float(self.t[i]), self.dt, self.margin, self.mode, buf))
            out[i] = torch.tensor(list(buf)).view(3, 3)
        return out.to(self.device)

    def advance(self, pose, vel, fallen):
        self.pose, self.vel, self.t = pose.double().cpu(), vel.double().cpu(), self.t + self.dt
        fallen = fallen.cpu()
        pairs = ((0, 1), (0, 2), (1, 2))
        gap = torch.stack([(self.pose[:, i, :2] - self.pose[:, j, :2]).norm(dim=-1) for i, j in pairs], -1).min(-1).values
        box = torch.stack([clearance(self.pose[:, i], self.pose[:, j], HALF) for i, j in pairs], -1).min(-1).values
        self.nearest, self.clear = torch.minimum(self.nearest, gap), torch.minimum(self.clear, box)
        there = ((self.pose[..., :2] - torch.tensor(GOAL, dtype=torch.float64)).norm(dim=-1) <= TOLERANCE).all(-1)
        down, crash = fallen.any(-1), box <= 0
        failed, over = down | crash, there | (self.t >= self.seconds - 1e-6)
        self.trace.append([round(x, 4) for x in (float(self.t[0]), *self.pose[0].flatten().tolist())])
        for i in (failed | over).nonzero().flatten().tolist():
            self.finished.append(dict(
                world=i, seconds=round(float(self.t[i]), 2), arrived=bool(there[i]), fall=bool(down[i]), collision=bool(crash[i]),
                who=[NAMES[k] for k in fallen[i].nonzero().flatten().tolist()], guard_stop=bool(self.stopped[i] > 0),
                min_distance=round(float(self.nearest[i]), 4), min_clearance=round(float(self.clear[i]), 4),
                success=bool(there[i] and not failed[i] and self.nearest[i] >= NEAREST)))
        # the base class of Isaac Lab wants these on its own device
        return torch.zeros(self.n, 3, device=self.device), failed.to(self.device), (over & ~failed).to(self.device)

    def observe(self):
        return torch.zeros(self.n, 3, OBS_DIM, device=self.device)


def first_rows(task):
    """First episode of every world; later ones would favour worlds that end early."""
    seen = {}
    for r in task.finished:
        seen.setdefault(r["world"], r)
    return [seen[i] for i in sorted(seen)]


def report(name, rows):
    ok = [r["seconds"] for r in rows if r["success"]]
    out = dict(case=name, episodes=len(rows), success=len(ok), arrived=sum(r["arrived"] for r in rows), falls=sum(r["fall"] for r in rows),
               collisions=sum(r["collision"] for r in rows), guard_stops=sum(r["guard_stop"] for r in rows),
               too_close=sum(r["min_distance"] < NEAREST for r in rows), min_distance=min(r["min_distance"] for r in rows),
               mean_seconds=round(sum(ok) / len(ok), 1) if ok else None)
    print("CROSSING", json.dumps(out), flush=True)
    return out


def point(a):
    """Point robots that follow slowly and late, as in kinematic.py: finds mistakes in the connection, says nothing about walking."""
    lag, spread = 0.3, 0.15                                      # s, +- per robot
    torch.manual_seed(a.seed)
    task = CrossingTask(a.num_envs, seconds=a.seconds, margin=a.margin, controller=a.controller)
    ids = torch.arange(a.num_envs)
    task.reset(ids, task.start_poses(ids))
    gain = torch.tensor(REACHED) + spread * (2 * torch.rand(a.num_envs, 3, 3) - 1)
    pose, vel = task.pose.clone(), task.vel.clone()
    while len({r["world"] for r in task.finished}) < a.num_envs:
        vel = vel + task.dt / lag * (gain * task.command() - vel)
        c, s = torch.cos(pose[..., 2]), torch.sin(pose[..., 2])
        pose = pose + task.dt * torch.stack([c * vel[..., 0] - s * vel[..., 1], s * vel[..., 0] + c * vel[..., 1], vel[..., 2]], -1)
        task.advance(pose, vel, torch.zeros(a.num_envs, 3, dtype=torch.bool))
    return first_rows(task), task.trace


def walk(a, app):
    from isaac_lab.swarm.swarm_core import TaskCfg
    from isaac_lab.swarm.swarm_env import WALK_EVERY, SwarmEnv, make_cfg
    cfg = make_cfg(3, a.num_envs, a.seed, a.seconds + 1)
    cfg.decimation = WALK_EVERY                                  # command and guard at 50 Hz, like the walking policy
    if a.video:
        cfg.viewer.eye, cfg.viewer.lookat, cfg.viewer.origin_type, cfg.viewer.env_index = (2.6, -2.6, 2.4), (0.0, 0.0, 0.1), "env", 0
        cfg.viewer.resolution = (1280, 720)
    env = SwarmEnv(cfg, TaskCfg(robots=3), a.usd, a.policy, "v03", render_mode="rgb_array" if a.video else None)
    task = env.task = CrossingTask(a.num_envs, env.device, a.seconds, env.step_dt, a.margin, a.controller)
    frames = None
    if a.video:
        import imageio
        frames = imageio.get_writer(str(Path(a.out) / f"{a.controller}.mp4"), fps=25)
    with torch.no_grad():
        env.reset()
        zero = {x: torch.zeros(a.num_envs, 3, device=env.device) for x in env.possible_agents}
        k = 0
        while len({r["world"] for r in task.finished}) < a.num_envs and app.is_running():
            for i, w in enumerate(env.walkers):                  # roll and pitch for the guard, from gravity in the body frame
                g = w.robot.data.projected_gravity_b.double().cpu()
                task.tilt[:, i, 0] = torch.atan2(-g[:, 1], -g[:, 2])
                task.tilt[:, i, 1] = torch.atan2(g[:, 0], (g[:, 1] ** 2 + g[:, 2] ** 2).sqrt())
            env.step(zero)
            # world 0 starts again when it is done: stop filming there
            if frames and k % 2 == 0 and not any(r["world"] == 0 for r in task.finished):
                frames.append_data(env.render())
            k += 1
    if frames:
        frames.close()
    return first_rows(task), task.trace


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=("build", "point", "walk"))
    p.add_argument("--controller", choices=("brake", "cbf"), default="brake")
    p.add_argument("--num_envs", type=int, default=2)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--margin", type=float, default=0.05)
    p.add_argument("--seed", type=int, default=501)
    p.add_argument("--policy")
    p.add_argument("--usd")
    p.add_argument("--out", help="new folder outside the repository")
    p.add_argument("--video", action="store_true")
    app = None
    if "walk" in sys.argv[1:2]:
        from isaaclab.app import AppLauncher                     # Isaac Sim must start before anything else of Isaac Lab
        AppLauncher.add_app_launcher_args(p)
    a = p.parse_args()
    if a.mode == "build":
        print(build())
        return
    if a.out:
        out = Path(a.out).expanduser().resolve()
        if REPO in (out, *out.parents):
            sys.exit("--out must be outside the repository")
        out.mkdir(parents=True, exist_ok=True)
        a.out = str(out)
    if a.mode == "walk":
        if not (a.policy and a.usd and a.out):
            sys.exit("walk needs --policy, --usd and --out")
        for f in (Path(a.policy) / "policy.json", Path(a.policy) / "policy.npz", Path(a.usd), LIB):
            if not f.expanduser().exists():
                sys.exit(f"not found: {f}" + (" (run build first)" if f == LIB else ""))
        a.policy, a.usd = str(Path(a.policy).expanduser().resolve()), str(Path(a.usd).expanduser().resolve())
        a.enable_cameras = a.enable_cameras or a.video
        app = AppLauncher(a).app
    rows, trace = walk(a, app) if a.mode == "walk" else point(a)
    result = report(f"{a.mode} {a.controller}", rows)
    if a.out:
        commit = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
        name = f"{a.mode}_{a.controller}_{a.num_envs}"
        (Path(a.out) / f"{name}.json").write_text(json.dumps(dict(commit=commit, args=vars(a), summary=result, rows=rows, trace_world0=trace), default=str))
    print("CROSSING_DONE", flush=True)
    if app:
        app.close()


if __name__ == "__main__":
    sys.path.insert(0, str(REPO))
    main()
