"""BatchPolicy gives the same actions as the robot's StudentPolicy, with and without a trot clock: python3 test_exported_policy.py"""
import json
import sys
import tempfile
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "robot/deploy"))
from exported_policy import BatchPolicy  # noqa: E402
from policy_runtime import StudentPolicy  # noqa: E402

JOINTS = [f"{leg}_{p}" for leg in ("lf", "rf", "lb", "rb") for p in ("shoulder", "thigh", "shin")]
TERMS = [("base_ang_vel", 3), ("projected_gravity", 3), ("joint_pos", 12), ("joint_vel", 12), ("actions", 12), ("velocity_commands", 3)]


def compare(folder, robots=5, steps=20):
    rng = np.random.default_rng(1)
    many, single = BatchPolicy(folder, robots), [StudentPolicy(folder) for _ in range(robots)]
    worst = 0.0
    for k in range(steps):
        w, g, c = (rng.normal(size=(robots, 3)) for _ in range(3))
        q, qd, t = rng.normal(size=(robots, 12)), rng.normal(size=(robots, 12)), 0.02 * k + 0.1 * np.arange(robots)
        if k == 10:                                                              # one robot fell
            many.reset(torch.arange(robots) == 2)
            single[2].reset()
        a = many.act(*(torch.tensor(x, dtype=torch.float32) for x in (w, g, c, q, qd, t))).numpy()
        b = np.array([s.step(w[i], g[i], c[i], q[i], qd[i], t[i])[1] for i, s in enumerate(single)])
        worst = max(worst, np.abs(a - b).max() / max(1.0, np.abs(b).max()))
    return worst


def fake(folder, clock):
    rng, terms = np.random.default_rng(0), TERMS + ([("gait_phase", 2)] if clock else [])
    dims = [sum(d for _, d in terms), 16, 12]
    pose = [0.0, 0.35, -0.52] * 4
    (Path(folder) / "policy.json").write_text(json.dumps(dict(
        obs_terms=[dict(name=n, dim=d, scale=None, clip=None) for n, d in terms], obs_joint_names=JOINTS, action_joint_names=JOINTS,
        default_joint_pos=pose, obs_default_joint_pos=pose, action_scale=0.25, raw_limit=1.0, clip=None,
        trot=dict(legs=["lf", "rb", "rf", "lb"], period=0.5, thigh_swing=0.16, shin_lift=0.4, max_amp=0.25, stand_cmd=0.05))))
    np.savez(Path(folder) / "policy.npz", obs_mean=rng.normal(size=dims[0]), obs_std=rng.uniform(0.5, 2, dims[0]),
             **{f"W{i}": 0.3 * rng.normal(size=(dims[i + 1], dims[i])) for i in range(2)}, **{f"b{i}": rng.normal(size=dims[i + 1]) for i in range(2)})


if __name__ == "__main__":
    for folder in sys.argv[1:]:                                                  # real exports
        print(folder, f"largest relative difference {compare(folder):.1e}")
    for clock in (False, True):
        with tempfile.TemporaryDirectory() as d:
            fake(d, clock)
            worst = compare(d)
            print(f"trot clock {clock}: largest relative difference {worst:.1e}")
            assert worst < 1e-4
    print("OK")
