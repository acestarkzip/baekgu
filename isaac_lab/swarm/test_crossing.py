"""crossing.py: python3 test_crossing.py. Needs g++ and torch.

Point robots through the C++ library, then the whole `walk` path against the stand-ins of test_swarm_env.py, whose bodies are
pushed along at 70 % of the command. No physics: this says nothing about walking or about Isaac Lab itself.
"""
import math
import tempfile
import types
from pathlib import Path

import crossing
import test_swarm_env as fake
import torch


def main():
    with tempfile.TemporaryDirectory() as tmp:
        crossing.LIB = crossing.build(Path(tmp) / "libbaekgu_swarm.so")
        crossing.CrossingTask.__init__.__defaults__ = (*crossing.CrossingTask.__init__.__defaults__[:-1], crossing.LIB)
        a = types.SimpleNamespace(num_envs=3, seconds=60.0, margin=0.05, controller="brake", seed=1, video=False, usd="x.usd", policy=tmp, out=tmp)
        rows, trace = crossing.point(a)
        assert len(rows) == 3 and all(r["success"] and r["min_distance"] >= 0.6 for r in rows), rows
        assert len(trace[0]) == 10

        # a tilted robot: its guard stops for good, and the others do not get a stop from it
        t = crossing.CrossingTask(1, controller="brake")
        t.reset(torch.arange(1), t.start_poses([0]))
        t.t[0], t.tilt[0, 0, 0] = 2.0, 0.7
        first = t.command()
        assert float(t.stopped[0]) == 1 and first[0, 0].abs().sum() == 0 and first[0, 2].abs().sum() > 0
        t.tilt[:] = 0
        assert t.command()[0, 0].abs().sum() == 0

        fake.install()
        from isaac_lab.swarm.swarm_env import SwarmEnv
        fake.policy(Path(tmp))
        state, hit = SwarmEnv._state, []

        def moving(env):
            for w in env.walkers:
                v, q = 0.7 * w.view.cmd, w.robot.data.root_quat_w
                yaw = 2 * torch.atan2(q[:, 3], q[:, 0])
                w.robot.data.root_lin_vel_b = torch.cat([v[:, :2], torch.zeros(3, 1)], 1)
                w.robot.data.root_pos_w[:, 0] += env.step_dt * (torch.cos(yaw) * v[:, 0] - torch.sin(yaw) * v[:, 1])
                w.robot.data.root_pos_w[:, 1] += env.step_dt * (torch.sin(yaw) * v[:, 0] + torch.cos(yaw) * v[:, 1])
                w.robot.goals.clear()
            hit.append(env.step_dt)
            return state(env)
        SwarmEnv._state = moving
        rows, _ = crossing.walk(a, types.SimpleNamespace(is_running=lambda: True))
        assert math.isclose(hit[0], 0.02)
        assert len(rows) == 3 and all(r["success"] for r in rows), rows
        assert crossing.report("test", rows)["success"] == 3
    print("CROSSING_WIRING_OK (no physics)")


if __name__ == "__main__":
    main()
