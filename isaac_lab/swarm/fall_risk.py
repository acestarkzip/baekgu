"""Train a simulation-only 0.5 s fall warning model. Never feeds actions back."""
import argparse
import json
import sys
import time
from pathlib import Path

import torch
from torch import nn


def samples(frames, rows):
    # frames[t] precedes action t. Keep the first episode only, never read a reset.
    if [r["world"] for r in rows] != list(range(frames.size(1))):
        raise ValueError("missing or unordered first episodes")
    end = torch.tensor([round(r["seconds"] * 10) for r in rows], device=frames.device)
    if end.min() < 1 or end.max() > len(frames) or not torch.isfinite(frames).all():
        raise ValueError("invalid episode length or nonfinite features")
    fell = torch.tensor([bool(r["fall"]) for r in rows], device=frames.device)
    left = end[None, :] - torch.arange(len(frames), device=frames.device)[:, None]
    # Censor incomplete negative horizons, e.g. collision or simulation timeout.
    valid = (left >= 5) | ((left > 0) & fell)
    labels = (left <= 5) & fell
    return frames[valid], labels[valid].float()


def fit(train, test, seed, out):
    x, y = train
    u, v = test
    pos = int(y.sum())
    if not 0 < pos < len(y) or not len(v):
        return {"trained": False, "reason": "insufficient labels", "train_positive": pos}
    torch.manual_seed(seed)
    mean, scale = x.mean(0), x.std(0).clamp_min(1e-5)
    x, u = (x - mean) / scale, (u - mean) / scale
    model = nn.Sequential(nn.Linear(x.size(1), 64), nn.ReLU(), nn.Linear(64, 1)).to(x.device)
    opt = torch.optim.Adam(model.parameters(), lr=0.002)
    loss = nn.BCEWithLogitsLoss(pos_weight=y.new_tensor((len(y) - pos) / pos))
    for _ in range(12):
        for ids in torch.randperm(len(y), device=x.device).split(2048):
            opt.zero_grad()
            err = loss(model(x[ids]).flatten(), y[ids])
            err.backward()
            opt.step()
    with torch.no_grad():
        score = model(u).flatten()
        if not torch.isfinite(score).all():
            raise ValueError("invalid predictions")
        alarm, event = score >= 0, v.bool()
        tp, fp = int((alarm & event).sum()), int((alarm & ~event).sum())
        fn, tn = int((~alarm & event).sum()), int((~alarm & ~event).sum())
    torch.save(dict(weights=model.state_dict(), mean=mean, scale=scale), out / "risk.pt")
    return dict(trained=True, train_samples=len(y), train_positive=pos, test_samples=len(v),
                tp=tp, fp=fp, fn=fn, tn=tn, recall=tp/(tp+fn) if tp+fn else None,
                false_alarm=fp/(fp+tn) if fp+tn else None)


def collect(env, seed, drop, out, split):
    from isaac_lab.swarm import learn, swarm_core
    env.task.cfg.drop = drop
    frames = []

    def act(obs):
        features = []
        for walker in env.walkers:
            d = walker.robot.data
            features.extend([d.projected_gravity_b, d.root_ang_vel_b, d.root_lin_vel_b])
        frames.append(torch.cat(features, dim=1))
        return swarm_core.rule_tuned(obs)

    rows = learn.play(env, act, seed)
    frames = torch.stack(frames)
    if len(rows) != env.num_envs:
        raise ValueError("missing episodes")
    rows = rows[split]
    data = samples(frames[:, split], [dict(r, world=i) for i, r in enumerate(rows)])
    # A compact trace for one failure and one non-fall, never cross an episode.
    traces = {}
    for row in rows:
        key = str(bool(row["fall"]))
        if key not in traces:
            end = round(row["seconds"] * 10)
            traces[key] = (row["world"], frames[max(0, end-20):end, row["world"]].cpu().clone())
    torch.save(traces, out / f"trace-{seed}.pt")
    (out / f"episodes-{seed}.json").write_text(json.dumps(rows, allow_nan=False))
    stats = dict(seed=seed, drop=drop, worlds=len(rows), falls=sum(r["fall"] for r in rows),
                 collisions=sum(r["collision"] for r in rows),
                 success=sum(int(swarm_core.success(r, env.task.cfg)) for r in rows))
    return data, stats


def main():
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser()
    for key in ("policy", "usd", "out"):
        parser.add_argument("--" + key, required=True)
    parser.add_argument("--trial", type=int, required=True)
    parser.add_argument("--worlds", type=int, choices=(128, 256, 512, 1024, 2048, 4096), default=128)
    AppLauncher.add_app_launcher_args(parser)
    a = parser.parse_args()
    out = Path(a.out)
    app = AppLauncher(a).app
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from isaac_lab.swarm.swarm_core import TaskCfg
    from isaac_lab.swarm.swarm_env import SwarmEnv, make_cfg, TOTAL_KG

    seed = 10000 + a.trial // 6
    mass = [0, 0.15, 0.30][a.trial % 3]
    drop = [0.1, 0.3][(a.trial // 3) % 2]
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA required")
    split = a.worlds * 3 // 4
    env = SwarmEnv(make_cfg(3, a.worlds, seed, 30.0), TaskCfg(robots=3), a.usd, a.policy)
    try:
        if mass:
            env.mass = [w.set_mass(TOTAL_KG + mass) for w in env.walkers]
        # Disjoint worlds preserve the split even for servo parameters fixed at creation.
        torch.cuda.synchronize()
        t0 = time.monotonic()
        data, stats = collect(env, seed * 2, drop, out, slice(0, split))
        # Second rollout uses a new task seed. Reserve the last quarter of worlds for testing.
        other, check = collect(env, seed * 2 + 1, drop, out, slice(split, a.worlds))
        torch.cuda.synchronize()
        t1 = time.monotonic()
        model = fit(data, other, seed, out)
        torch.cuda.synchronize()
        timing = dict(collect_s=round(t1-t0, 3), fit_s=round(time.monotonic()-t1, 3))
        result = dict(trial=a.trial, worlds=a.worlds, gpu=torch.cuda.get_device_name(), seed=seed, extra_kg=mass, train=stats, test=check,
                      model=model, timing=timing)
        (out / "result.json").write_text(json.dumps(result, allow_nan=False))
        print("RISK_DONE", result, flush=True)
    finally:
        env.close()
        app.close()


if __name__ == "__main__":
    main()
