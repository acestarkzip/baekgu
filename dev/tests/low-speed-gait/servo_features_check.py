#!/usr/bin/env python3
"""Do the check before walking and the soft legs work? CPU simulation (MuJoCo) of the loop in crawl_gui.py, no window, no hardware.

    pip install numpy mujoco
    python3 servo_features_check.py healthy 24        # healthy robots: how often does the check complain for nothing?
    python3 servo_features_check.py swapped 12        # two servos of the same kind in different legs are swapped
    python3 servo_features_check.py slow 12           # one servo without its acceleration setting (8.5 instead of 47 rad/s^2)
    python3 servo_features_check.py wall 8            # walks into a wall: how hard does it push, per torque limit?
    python3 servo_features_check.py press 8           # a raised leg meets something fixed: how hard does it press?
    python3 servo_features_check.py walk 8            # forward, turn, backward, STOP: does it stay upright, per torque limit?

Every run draws its own floor friction (0.5-0.9), calibration errors (+-0.03 rad), servo acceleration (-8..+10 %) and reading
noise (load 2 %, IMU 0.003 rad, whole encoder counts). A run is one robot; the numbers are no promise for the real one.
"""
import contextlib
import io
import multiprocessing
import sys

import numpy as np

from crawl_gui import FAULTS, JOINTS, Sim
from phone_server import CommandSource
from self_check import LIFT, SHIFT, pose
from supervisor import SIT, STOP

CAPS = (None, 0.5, 0.4, 0.3)


class Phone(CommandSource):
    """A phone that never goes silent."""
    def latest(self):
        return self.cmd, self.now(), self.stop


def robot(seed):
    rng, src = np.random.default_rng(seed), Phone()
    sim = Sim(src, mu=rng.uniform(0.5, 0.9))
    src.now = lambda: sim.t
    sim.zero, sim.noise, sim.acc = rng.uniform(-0.03, 0.03, 12), rng, sim.acc * rng.uniform(0.92, 1.1, 12)
    return sim, src, rng


def ticks(sim, seconds):
    """Runs the loop; returns the largest tilt (rad) and the last state."""
    tilt, state = 0.0, None
    for _ in range(round(seconds * 50)):
        state = sim.tick()
        tilt = max(tilt, 2 * float(np.hypot(sim.d.qpos[4], sim.d.qpos[5])))
    return tilt, state


def check(kind, seed):
    sim, src, rng = robot(seed)
    k = seed % 12
    if kind == "slow":
        sim.fault, sim.acc[k] = "slow", 8.5
    elif kind == "swapped":
        other = (k + 3 * rng.integers(1, 4)) % 12
        sim.fault, sim.wire[[k, other]] = "wrong", [other, k]
    ticks(sim, 1)
    sim.start_check()
    tilt = 0.0
    while sim.check.active:
        tilt = max(tilt, ticks(sim, 0.1)[0])
    found = {j: v[0] for j, v in sim.check.problems.items()}
    if kind == "healthy":
        good = sim.check.ok
    elif kind == "slow":
        good = found == {JOINTS[k]: "slow"}
    else:
        good = bool(found)                              # never "ready to walk"; the kind is counted in main()
    f = [x for x in sim.check.found.values() if x]
    return dict(good=good, wrong="wrong" in found.values(), text=f"{'' if kind == 'healthy' else JOINTS[k]} {found} {sim.check.why or ''}", tilt=tilt,
                rise=max(x["rise"] or 9 for x in f) if f else 0, lean=max(x["lean"] for x in f) if f else 0)


def wall(cap, seed):
    sim, src, rng = robot(seed)
    sim.cap = cap
    sim.body.soft(100 * (cap or 1))
    ticks(sim, 2.5)
    sim.put_wall(True)
    src.cmd, push, why = (0.1, 0.0, 0.0), [], None
    for k in range(round(12 * 50)):
        state = sim.tick()
        push.append(sim.wall_force())
        if state in (SIT, STOP):
            why = sim.said[1]
            break
    push = np.array(push)
    hit = np.flatnonzero(push > 0.5)
    return dict(peak=push.max(), mean=push[hit[0]:].mean() if len(hit) else 0, why=why, after=(len(push) - hit[0]) * 0.02 if len(hit) else None)


class Reach:
    """Instead of the gait: lift the left front leg, then swing its thigh forward against whatever is there."""
    feet_down = True

    def __init__(self, sim):
        self.sim, self.t0 = sim, sim.t
        away = pose(-SHIFT[0], -SHIFT[1])
        self.ways = [(1.0, list(sim.target)), (0.6, away), (0.6, pose(-SHIFT[0], -SHIFT[1], "lf", LIFT))]
        self.end = list(self.ways[-1][1])
        self.end[JOINTS.index("lf_thigh")] -= 0.45

    def step(self, cmd):
        t = self.sim.t - self.t0 - self.ways[0][0]
        for (_, a), (seconds, b) in zip(self.ways, self.ways[1:]):
            if t < seconds:
                k = 0.5 - 0.5 * np.cos(np.pi * max(0.0, t) / seconds)
                return [x + (y - x) * k for x, y in zip(a, b)]
            t -= seconds
        k = min(1.0, t / 0.5)
        return [x + (y - x) * k for x, y in zip(self.ways[-1][1], self.end)]


def press(cap, seed):
    """The raised leg meets something that does not give way: how hard does it press?"""
    sim, src, rng = robot(seed)
    sim.cap = cap
    sim.body.soft(100 * (cap or 1))
    sim.gait = Reach(sim)
    ticks(sim, 2.2)
    foot = [sim.d.geom_xpos[g] for g in range(sim.m.ngeom) if sim.m.geom_type[g] == sim.mj.mjtGeom.mjGEOM_SPHERE][0]
    sim.d.mocap_pos[sim.wall] = [foot[0] + 0.04, foot[1], 0.02]                   # top at 17 cm: below the body
    push, why = [], None
    for _ in range(100):
        state = sim.tick()
        push.append(sim.wall_force())
        if state in (SIT, STOP):
            why = sim.said[1]
            break
    return dict(peak=max(push), mean=float(np.median(sorted(push)[-10:])), why=why)


def walk(cap, seed):
    sim, src, rng = robot(seed)
    sim.cap = cap
    sim.body.soft(100 * (cap or 1))
    tilt, x = 0.0, []
    for seconds, cmd in ((3, (0, 0, 0)), (6, (0.1, 0, 0)), (3, (0, 0, 0)), (5, (0, 0, 0.3)), (4, (0, 0, 0)), (6, (-0.1, 0, 0)), (3, (0, 0, 0))):
        src.cmd, a = cmd, sim.d.qpos[:2].copy()
        t, state = ticks(sim, seconds)
        tilt = max(tilt, t)
        x.append(float(np.hypot(*(sim.d.qpos[:2] - a))))
        if state in (SIT, STOP):
            return dict(ok=False, why=sim.said[1], tilt=tilt, speed=0)
    return dict(ok=True, why=None, tilt=tilt, speed=x[1] / 6)


def job(a):
    name, key, seed = a
    with contextlib.redirect_stdout(io.StringIO()):
        return a, dict(wall=wall, walk=walk, press=press).get(name, check)(key, seed)


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("healthy", "swapped", "slow", "wall", "walk", "press"):
        sys.exit(__doc__)
    name, runs = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 12
    keys = CAPS if name in ("wall", "walk", "press") else (name,)
    with multiprocessing.Pool() as pool:
        out = {}
        for (_, key, seed), r in pool.imap_unordered(job, [(name, key, s) for key in keys for s in range(runs)]):
            out.setdefault(key, []).append(r)
            if "good" in r and not r["good"]:
                print(f"   run {seed}: {r['text']}", flush=True)
    for key in keys:
        o, col = out[key], lambda k: [x[k] for x in out[key]]
        limit = "" if name not in ("wall", "walk", "press") else f"torque limit {round(100 * (key or 1)):3d} %: "
        if name == "wall":
            print(f"{limit}push on the wall mean {np.mean(col('mean')):.1f} N, peak median {np.median(col('peak')):.1f} N, largest {max(col('peak')):.1f} N;",
                  f"stopped by itself {sum(bool(w) for w in col('why'))}/{runs}: jam noticed {sum('걸림' in (w or '') for w in col('why'))},",
                  f"tilt {sum('기울기' in (w or '') for w in col('why'))}")
        elif name == "press":
            print(f"{limit}the blocked leg presses with {np.median(col('mean')):.1f} N ({min(col('mean')):.1f}-{max(col('mean')):.1f});",
                  f"noticed {sum('걸림' in (w or '') for w in col('why'))}/{runs}", sorted({w for w in col("why") if w}))
        elif name == "walk":
            print(f"{limit}upright and walking {sum(col('ok'))}/{runs}, tilt up to {np.degrees(max(col('tilt'))):.0f} deg,",
                  f"forward {np.mean([x['speed'] for x in o if x['ok']] or [0]):.3f} m/s", sorted({w for w in col("why") if w}))
        else:
            print(f"{name}: right answer {sum(col('good'))}/{runs}" + (f" (named as a wrong connection {sum(col('wrong'))})" if name == "swapped" else "") + ",",
                  f" slowest move {max(col('rise')):.3f} s, lean of the body while the lifted leg "
                  f"moves up to {max(col('lean')):.4f} rad, tilt during the check up to {np.degrees(max(col('tilt'))):.0f} deg")


if __name__ == "__main__":
    assert set(FAULTS) >= {"slow", "wrong"}
    main()
