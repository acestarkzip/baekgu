"""Simulation-only behavior cloning experiment. No hardware IO, no policy deployment."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DT = 0.02
CASES = {
    "stop": (0.0, 0.0, 0.0), "forward": (0.1, 0.0, 0.0),
    "backward": (-0.1, 0.0, 0.0), "left_turn": (0.0, 0.0, 0.3),
    "right_turn": (0.0, 0.0, -0.3), "mixed": None,
}
# Gyro, gravity, command, q, qd, previous target, previous command, time/phase.
FEATURE_DIM = 51
ACTION_DIM = 12
SCHEMA = "baekgu-sim-bc-target-v1"


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def private_dir(path):
    path = Path(path).expanduser().resolve()
    if path == ROOT or ROOT in path.parents:
        raise ValueError("outputs must be outside the repository")
    path.mkdir(parents=True, exist_ok=False)
    return path


def provenance():
    def git(*args):
        return subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    return dict(commit=git("rev-parse", "HEAD"), dirty=bool(git("status", "--porcelain")),
                argv=sys.argv, numpy=np.__version__, timestamp=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))


def split_episodes(n, seed):
    """Split whole trajectories before fitting normalization or model weights."""
    if n < 10:
        raise ValueError("at least 10 episodes required (50 recommended)")
    ids = np.random.default_rng(seed).permutation(n)
    a, b = int(n * .7), int(n * .85)
    return {"train": ids[:a], "val": ids[a:b], "test": ids[b:]}


def command(case, t):
    if t < 2.0:
        return np.zeros(3)
    if case == "mixed":
        schedule = ("forward", "left_turn", "stop", "backward", "right_turn")
        case = schedule[min(len(schedule) - 1, int((t - 2) / 2))]
    return np.asarray(CASES[case], dtype=np.float64)


def features(gyro, gravity, cmd, q, qd, previous, previous_cmd, t):
    phase = 2 * math.pi * t / 1.8
    # No ground-truth base velocity, privileged servo parameters, or expert internal state.
    x = np.r_[gyro, gravity, cmd, q, qd, previous, previous_cmd, math.sin(phase), math.cos(phase), min(t, 2.0) / 2.0]
    if x.shape != (FEATURE_DIM,) or not np.isfinite(x).all():
        raise ValueError("invalid observation")
    return x.astype(np.float32)


def imports():
    sys.path.insert(0, str(ROOT / "mujoco_sim"))
    from policy_walk import Robot, JOINTS, STAND, leg_limits, load_policy
    from crawl_gait import CrawlController
    return Robot, JOINTS, STAND, leg_limits, load_policy, CrawlController


class Adapter:
    """Same 12-joint target interface for experts and learner in policy_walk.Robot."""

    def __init__(self, expert, leg, folder=None, learner=None):
        _, names, stand, limits, load, crawl = imports()
        self.obs_names = self.act_names = list(names)
        self.stand = np.array(stand)
        self.low, self.high = limits(leg)[0].T
        self.kind = expert
        self.crawl = crawl() if expert == "crawl" else None
        self.policy = load(folder) if expert == "policy4" else None
        self.learner = learner
        if expert == "policy4":
            self.to_obs = [names.index(j) for j in self.policy.obs_names]
            self.to_action = [self.policy.act_names.index(j) for j in names]
        self.last_sample = None
        self.reset()

    def reset(self):
        self.previous = np.clip(self.stand, self.low, self.high)
        self.previous_cmd = np.zeros(3)
        self.first = True
        if self.crawl is not None:
            self.crawl.start_from(None)
        if self.policy is not None:
            self.policy.reset()
        # Preserve last_sample through Robot's fall-triggered reset.

    def step(self, gyro, gravity, cmd, q, qd, t):
        x = features(gyro, gravity, cmd, q, qd, self.previous, self.previous_cmd, t)
        if self.crawl is not None:
            if self.first:
                self.crawl.start_from(q)
            y = self.crawl.step(cmd)
        elif self.policy is not None:
            y, _ = self.policy.step(gyro, gravity, cmd, q[self.to_obs], qd[self.to_obs], t)
            y = y[self.to_action]
        else:
            y = self.learner(x)
        y = np.asarray(y, dtype=np.float64)
        if y.shape != (ACTION_DIM,) or not np.isfinite(y).all():
            raise ValueError("invalid action")
        y = np.clip(y, self.low, self.high)
        self.last_sample = (x, y.astype(np.float32))
        self.previous, self.previous_cmd, self.first = y.copy(), np.array(cmd), False
        return y, np.zeros(ACTION_DIM)


def rollout(adapter, case, seed, seconds, leg, servo, capture=False):
    Robot, *_ = imports()
    robot = Robot(adapter, servo=servo, seed=seed, leg=leg, pairs=True, accel=40.0)
    frames, targets, fallen = [], [], []
    sq, samples, work_steps, hard_steps = np.zeros(12), 0, 0, 0
    err, velocities, commands = [], [], []
    steps = round(seconds / DT)
    for k in range(steps):
        cmd = command(case, k * DT)
        load = robot.step(cmd)
        did_fall = load is None
        if capture:
            x, y = adapter.last_sample
            frames.append(x)
            targets.append(y)
            fallen.append(did_fall)
        if load is not None:
            sq += (load ** 2).sum(axis=0)
            samples += load.shape[0]
        d = robot.d
        q = d.qpos[7:]
        # After a fall Robot has already reset; the fall is counted, but the terminal pose/load is not available.
        if not did_fall:
            work_steps += int(np.any((q < robot.low - 1e-4) | (q > robot.high + 1e-4)))
            bounds = robot.m.jnt_range[1:]
            hard_steps += int(np.any((q < bounds[:, 0] - 1e-4) | (q > bounds[:, 1] + 1e-4)))
        if k * DT >= 2.0:
            velocity = np.zeros(3) if did_fall else np.r_[(d.xmat[1].reshape(3, 3).T @ d.qvel[:3])[:2], d.qvel[5]]
            err.append((velocity - cmd) ** 2)
            velocities.append(velocity)
            commands.append(cmd)
    rms = np.sqrt(np.mean(err, axis=0))
    mean_v = np.mean(velocities, axis=0)
    cmd_array = np.asarray(commands)
    vel_array = np.asarray(velocities)
    # Directional progress on commanded axes; standing still cannot pass moving cases.
    active = np.abs(cmd_array) > 1e-6
    ratios = [(vel_array[:, j][active[:, j]] * np.sign(cmd_array[:, j][active[:, j]])).sum() /
              np.abs(cmd_array[:, j][active[:, j]]).sum() for j in range(3) if active[:, j].any()]
    progress = float(min(ratios)) if ratios else None
    load_ratio = float(np.sqrt(sq / samples).max() / .98) if samples else None
    # Research-only strict metric, not the G07 gate or hardware acceptance.
    success = (robot.falls == 0 and hard_steps == 0 and
               rms[0] <= .05 and rms[1] <= .05 and rms[2] <= .15 and
               (progress is None or progress >= .5) and load_ratio is not None and load_ratio <= 1.0)
    metrics = dict(case=case, seed=seed, falls=robot.falls, steps=steps,
                   work_range_steps=work_steps, hard_range_steps=hard_steps,
                   vx_rmse=float(rms[0]), vy_rmse=float(rms[1]), yaw_rmse=float(rms[2]),
                   mean_velocity=mean_v.tolist(), directional_progress=progress,
                   max_servo_rms_over_rated=load_ratio, strict_success=bool(success))
    return metrics, (np.asarray(frames), np.asarray(targets), np.asarray(fallen)) if capture else None


def policy_hash(folder):
    if folder is None:
        return None
    return {name: digest(Path(folder) / name) for name in ("policy.json", "policy.npz")}


def collect(a):
    if a.expert == "policy4" and a.policy is None:
        raise ValueError("--policy is required for policy4")
    if a.expert == "crawl" and a.policy is not None:
        raise ValueError("--policy is only for the policy4 expert")
    splits = split_episodes(a.episodes, a.seed)
    out = private_dir(a.out)
    rows, actions, flags, episode, timestep, cases, results = [], [], [], [], [], [], []
    names = list(CASES)
    teacher = Adapter(a.expert, a.leg, a.policy)
    for e in range(a.episodes):
        case = names[e % len(names)]
        m, (x, y, f) = rollout(teacher, case, a.seed + e, a.seconds, a.leg, a.servo, capture=True)
        rows.append(x)
        actions.append(y)
        flags.append(f)
        episode.extend([e] * len(x))
        timestep.extend(np.arange(len(x)) * DT)
        cases.extend([e % len(names)] * len(x))
        results.append(m)
        print(f"episode {e + 1}/{a.episodes}: {case}, falls={m['falls']}", flush=True)
    data = out / "dataset.npz"
    np.savez_compressed(data, x=np.concatenate(rows), y=np.concatenate(actions), fall=np.concatenate(flags),
                        episode=np.asarray(episode), timestamp_s=np.asarray(timestep),
                        case=np.asarray(cases), **{f"split_{k}": v for k, v in splits.items()})
    import mujoco
    write_json(out / "manifest.json", dict(schema=SCHEMA, source=a.expert, expert_hash=policy_hash(a.policy),
               leg=a.leg, servo=a.servo, measured_fit_pairs=True, accel=40, dt=DT, episodes=a.episodes,
               seconds=a.seconds, collection_seed=a.seed, cases=names, samples=len(episode),
               splits={k: v.tolist() for k, v in splits.items()}, dataset_sha256=digest(data),
               mujoco=mujoco.__version__, provenance=provenance(), episode_metrics=results))
    print(f"COLLECT_OK {len(episode)} samples, {a.episodes} episodes -> {out}")


def load_dataset(folder):
    folder = Path(folder)
    meta = json.loads((folder / "manifest.json").read_text())
    path = folder / "dataset.npz"
    if meta["schema"] != SCHEMA or digest(path) != meta["dataset_sha256"]:
        raise ValueError("dataset schema or hash mismatch")
    with np.load(path, allow_pickle=False) as raw:
        data = {k: raw[k] for k in raw.files}
    x, y, ep = data["x"], data["y"], data["episode"]
    if (x.ndim != 2 or x.shape[1] != FEATURE_DIM or y.shape != (len(x), ACTION_DIM) or
            ep.shape != (len(x),) or not np.isfinite(x).all() or not np.isfinite(y).all()):
        raise ValueError("invalid dataset")
    for key in ("timestamp_s", "fall", "case"):
        if data[key].shape != (len(x),) or not np.isfinite(data[key]).all():
            raise ValueError("invalid " + key)
    masks = {}
    seen = set()
    for k in ("train", "val", "test"):
        ids = set(data["split_" + k].tolist())
        if not ids or ids & seen:
            raise ValueError("empty or leaking episode split")
        seen |= ids
        masks[k] = np.isin(ep, list(ids))
        if not masks[k].any():
            raise ValueError("empty split samples")
    if seen != set(ep.tolist()) or len(seen) != meta["episodes"]:
        raise ValueError("split does not cover episodes")
    for episode_id in seen:
        ts = data["timestamp_s"][ep == episode_id]
        if not np.allclose(ts, np.arange(len(ts)) * DT, rtol=0, atol=1e-6):
            raise ValueError("episode timestamps must start at zero and follow control dt")
    return meta, data, masks


class NumpyBC:
    def __init__(self, folder):
        folder = Path(folder)
        self.meta = json.loads((folder / "model.json").read_text())
        path = folder / "weights.npz"
        if self.meta["schema"] != SCHEMA or digest(path) != self.meta["weights_sha256"]:
            raise ValueError("model schema or hash mismatch")
        with np.load(path, allow_pickle=False) as d:
            self.mean, self.std = d["mean"], d["std"]
            self.layers = [(d[f"W{i}"], d[f"b{i}"]) for i in range(self.meta["layers"])]

    def __call__(self, x):
        x = (np.asarray(x, dtype=np.float32) - self.mean) / self.std
        for i, (w, b) in enumerate(self.layers):
            x = w @ x + b
            if i < len(self.layers) - 1:
                x = np.maximum(x, 0)  # same ReLU as torch
        return x


def train(a):
    import torch
    from torch import nn
    meta, data, mask = load_dataset(a.data)
    if a.device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA unavailable; use --device cpu only for smoke tests")
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)
    out = private_dir(a.out)
    x, y = data["x"].astype(np.float32), data["y"].astype(np.float32)
    mean, std = x[mask["train"]].mean(0), np.maximum(x[mask["train"]].std(0), 1e-3)
    inputs = torch.tensor((x - mean) / std, device=a.device)
    labels = torch.tensor(y, device=a.device)
    model = nn.Sequential(nn.Linear(FEATURE_DIM, 128), nn.ReLU(), nn.Linear(128, 128), nn.ReLU(),
                          nn.Linear(128, ACTION_DIM)).to(a.device)
    opt = torch.optim.AdamW(model.parameters(), lr=0.001)
    def mse(indices):
        with torch.no_grad():
            idx = torch.as_tensor(indices, dtype=torch.long, device=a.device)
            return float((model(inputs[idx]) - labels[idx]).square().mean().item())
    ids, val, test = (np.flatnonzero(mask[k]) for k in ("train", "val", "test"))
    best, state, curve = float("inf"), None, []
    for epoch in range(a.epochs):
        order = rng.permutation(ids)
        for offset in range(0, len(order), a.batch):
            idx = torch.as_tensor(order[offset:offset + a.batch], dtype=torch.long, device=a.device)
            loss = (model(inputs[idx]) - labels[idx]).square().mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
        v = mse(val)
        if not math.isfinite(v):
            raise ValueError("non-finite validation loss")
        curve.append(dict(epoch=epoch + 1, val_mse_rad2=v))
        if v < best:
            best = v
            state = {k: p.detach().cpu().clone() for k, p in model.state_dict().items()}
        if epoch == 0 or (epoch + 1) % 10 == 0:
            print(f"epoch {epoch + 1}/{a.epochs}: val MSE {v:.6g} rad^2", flush=True)
    model.load_state_dict(state)
    test_mse = mse(test)
    weights = dict(mean=mean, std=std)
    for i, layer in enumerate(m for m in model if isinstance(m, nn.Linear)):
        weights[f"W{i}"] = layer.weight.detach().cpu().numpy()
        weights[f"b{i}"] = layer.bias.detach().cpu().numpy()
    path = out / "weights.npz"
    np.savez(path, **weights)
    report = dict(schema=SCHEMA, layers=3, weights_sha256=digest(path), source=meta["source"],
                  expert_hash=meta["expert_hash"], leg=meta["leg"], servo=meta["servo"],
                  collection_seed=meta["collection_seed"], collection_episodes=meta["episodes"],
                  dataset_sha256=meta["dataset_sha256"], train_seed=a.seed, torch=torch.__version__,
                  device=a.device, best_val_mse_rad2=best, test_mse_rad2=test_mse,
                  split_samples={k: int(v.sum()) for k, v in mask.items()}, provenance=provenance())
    write_json(out / "model.json", report)
    exported = NumpyBC(out)
    subset = test[:1000]
    with torch.no_grad():
        reference = model(inputs[torch.as_tensor(subset, dtype=torch.long, device=a.device)]).cpu().numpy()
    parity = float(np.max(np.abs(np.stack([exported(x[i]) for i in subset]) - reference)))
    if not math.isfinite(parity) or parity > 1e-4:
        raise RuntimeError(f"export parity failed: {parity}")
    report.update(parity_samples=len(subset), parity_max_abs_rad=parity, curve=curve)
    write_json(out / "train_report.json", report)
    print(f"TRAIN_OK test RMSE={math.sqrt(test_mse):.6g} rad, parity={parity:.3g} rad -> {out}")


def evaluate(a):
    learner = NumpyBC(a.model)
    meta = learner.meta
    if meta["source"] == "policy4" and (a.policy is None or policy_hash(a.policy) != meta["expert_hash"]):
        raise ValueError("provide the identical expert policy used for collection")
    n = len(CASES) * a.episodes_per_case
    seen = range(meta["collection_seed"], meta["collection_seed"] + meta["collection_episodes"])
    if set(range(a.seed, a.seed + n)).intersection(seen):
        raise ValueError("evaluation seeds overlap collection seeds")
    report = json.loads((Path(a.model) / "train_report.json").read_text())
    if report["weights_sha256"] != meta["weights_sha256"] or not 0 <= report["parity_max_abs_rad"] <= 1e-4:
        raise ValueError("model has no verified export parity report")
    out = private_dir(a.out)
    reports = {}
    for name in ("expert", "bc"):
        adapter = Adapter(meta["source"] if name == "expert" else "bc", meta["leg"],
                          a.policy, learner=learner)
        reports[name] = []
        for i, case in enumerate(CASES):
            for e in range(a.episodes_per_case):
                seed = a.seed + i * a.episodes_per_case + e
                m, _ = rollout(adapter, case, seed, a.seconds, meta["leg"], meta["servo"])
                reports[name].append(m)
                print(f"{name} {case} seed={seed}: falls={m['falls']}, strict={m['strict_success']}", flush=True)
    summary = {}
    for name, rows in reports.items():
        summary[name] = {}
        for case in CASES:
            selected = [x for x in rows if x["case"] == case]
            loads = [x["max_servo_rms_over_rated"] for x in selected if x["max_servo_rms_over_rated"] is not None]
            summary[name][case] = dict(episodes=len(selected), falls=sum(x["falls"] for x in selected),
                strict_successes=sum(x["strict_success"] for x in selected),
                hard_range_steps=sum(x["hard_range_steps"] for x in selected),
                max_servo_rms_over_rated=max(loads) if loads else None,
                vx_rmse_mean=float(np.mean([x["vx_rmse"] for x in selected])),
                yaw_rmse_mean=float(np.mean([x["yaw_rmse"] for x in selected])))
    write_json(out / "evaluation.json", dict(schema=SCHEMA, model_sha256=meta["weights_sha256"],
               summary=summary, episodes=reports, provenance=provenance()))
    print(json.dumps(summary, indent=2))
    print(f"EVAL_OK (execution only, not a gate PASS) -> {out}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="mode", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--expert", choices=("crawl", "policy4"), default="crawl")
    c.add_argument("--policy", type=Path)
    c.add_argument("--episodes", type=int, default=50)
    c.add_argument("--seconds", type=float, default=12)
    c.add_argument("--seed", type=int, default=100)
    c.add_argument("--leg", choices=("old", "v03"), default="v03")
    c.add_argument("--servo", choices=("isaac", "servo"), default="servo")
    c.add_argument("--out", required=True, type=Path)
    t = sub.add_parser("train")
    t.add_argument("--data", required=True, type=Path)
    t.add_argument("--out", required=True, type=Path)
    t.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    t.add_argument("--seed", type=int, default=0)
    t.add_argument("--epochs", type=int, default=100)
    t.add_argument("--batch", type=int, default=512)
    e = sub.add_parser("eval")
    e.add_argument("--model", required=True, type=Path)
    e.add_argument("--policy", type=Path)
    e.add_argument("--out", required=True, type=Path)
    e.add_argument("--episodes-per-case", type=int, default=20)
    e.add_argument("--seconds", type=float, default=12)
    e.add_argument("--seed", type=int, default=10000)
    a = p.parse_args()
    if a.seed < 0 or (a.mode != "train" and (not math.isfinite(a.seconds) or a.seconds < 3)):
        p.error("seed must be nonnegative and seconds >= 3")
    if a.mode == "train" and min(a.epochs, a.batch) < 1:
        p.error("epochs and batch must be positive")
    if a.mode == "eval" and a.episodes_per_case < 1:
        p.error("episodes-per-case must be positive")
    {"collect": collect, "train": train, "eval": evaluate}[a.mode](a)


if __name__ == "__main__":
    main()
