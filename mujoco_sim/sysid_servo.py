#!/usr/bin/env python3
"""System identification: fit a MuJoCo servo to what the real STS3215-C018 did (mujoco.sysid). Reads logs, moves nothing.

    pip install numpy "mujoco[sysid]"
    python3 sysid_servo.py <folder with sts_char.py logs>          # the logs stay private

One free horn on one position servo. The model has five unknowns:
    accel     acceleration limit of the servo's own motion profile (rad/s^2)
    delay     time from sending a target to the start of the motion (s)
    kp, kv    stiffness and damping (N.m/rad, N.m.s/rad)
    friction  dry friction (N.m)
It is fitted on the 0.5 s trot of six servos and then checked on logs it has never seen: the other six servos, the slow
crawl and the sine sweeps. Only the check counts.

What logs WITHOUT load cannot tell: with a free horn the motion depends only on kp / J, kv / J and friction / J, so the
rotor inertia J itself is NOT identifiable. J is fixed at 0.018 here and the script shows that another J fits equally well.
J needs a known load: how far the horn sags under a known weight gives kp, and kp / J from these logs then gives J.
"""
import argparse
import contextlib
import io
import math
import re
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import mujoco.rollout
import numpy as np

DT, VMAX, J = 0.001, 5.0, 0.018                # 5.0 rad/s: measured top speed (register 84)
DAMPING = (0.4, 1.0, 2.0, 5.0)                 # N.m.s/rad, tried one by one
RAD = 2 * math.pi / 4096
ISAAC = dict(accel=40.0, delay=0.04, kp=25.0, kv=0.5, friction=0.0)       # what the Isaac evaluation assumes


def servo(kp, kv, friction, inertia):
    return mujoco.MjModel.from_xml_string(f'''<mujoco><option timestep="{DT}" integrator="implicitfast" gravity="0 0 0"/>
    <worldbody><body><inertial pos="0 0 0" mass="0.005" diaginertia="1e-6 1e-6 1e-6"/>
    <joint name="horn" axis="0 0 1" armature="{inertia}" frictionloss="{friction}"/></body></worldbody>
    <actuator><position joint="horn" kp="{kp}" kv="{kv}" forcerange="-2.94 2.94"/></actuator></mujoco>''')


def load(folder, pattern):
    """Logs whose name matches: list of (name, goal, angle) in rad from the start, every 1 ms."""
    out = []
    for f in sorted(Path(folder).rglob("*.csv")):
        if re.search(pattern, f.name):
            r = np.genfromtxt(f, delimiter=",", names=True)
            t = r["t"] - r["t"][0]
            grid = np.arange(0, t[-1], DT)
            held = np.clip(np.searchsorted(t, grid, side="right") - 1, 0, None)       # a target holds until the next one
            out.append((f.stem, (r["goal"][held] - r["pos"][0]) * RAD, (np.interp(grid, t, r["pos"]) - r["pos"][0]) * RAD))
    return out


def predict(p, logs, inertia=J):
    """Angles of the model for the targets of each log."""
    n = max(len(x[1]) for x in logs)
    goal = np.stack([np.pad(x[1], (0, n - len(x[1])), mode="edge") for x in logs])
    lag = p["delay"] / DT                                        # between two steps: mix them, so the fit sees a slope
    late = [np.concatenate([goal[:, :1].repeat(k, 1), goal], 1)[:, :n] for k in (math.floor(lag), math.floor(lag) + 1)]
    goal = late[0] * (1 - lag % 1) + late[1] * (lag % 1)
    sp, v, ctrl, dv = np.zeros(len(logs)), np.zeros(len(logs)), np.empty((len(logs), n, 1)), p["accel"] * DT
    for k in range(n):                                           # the servo's motion profile (gait-c018/servo_model.py)
        e = goal[:, k] - sp
        want = np.sign(e) * np.minimum(np.sqrt((0.5 * dv) ** 2 + 2 * p["accel"] * np.abs(e)) - 0.5 * dv, VMAX)
        new = v + np.clip(want - v, -dv, dv)
        nxt = sp + new * DT
        stop = ((goal[:, k] - nxt) * e <= 0) & (np.abs(v) <= dv)
        sp, v = np.where(stop, goal[:, k], nxt), np.where(stop, 0.0, new)
        ctrl[:, k, 0] = sp
    m = servo(p["kp"], p["kv"], p["friction"], inertia)
    start = np.zeros((len(logs), mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS)))
    state, _ = mujoco.rollout.rollout(m, mujoco.MjData(m), start, ctrl)
    return [state[i, :len(x[1]), 1] for i, x in enumerate(logs)]


def error(p, logs, **k):
    """RMS difference in degrees, one per log."""
    return [math.degrees(np.sqrt(np.mean((a - x[2]) ** 2))) for a, x in zip(predict(p, logs, **k), logs)]


def fit(logs, inertia=J, **fixed):
    """Best parameters for these logs; fixed: values that stay as given, such as kp=25."""
    from mujoco import sysid
    params = sysid.ParameterDict()
    for name, start, low, high in (("accel", 40, 15, 120), ("delay", 0.035, 0.005, 0.08), ("kp", 25, 2, 400),
                                   ("kv", 0.5, 0.02, 10), ("friction", 0.02, 0.0, 0.5)):
        params.add(sysid.Parameter(name, fixed.get(name, start), low, high, frozen=name in fixed))

    def residual(x, ps):
        ps.update_from_vector(np.ravel(x))
        p = {k: float(v.value[0]) for k, v in ps.items()}
        return [(a - log[2])[::5] for a, log in zip(predict(p, logs, inertia), logs)], None, None

    scale = [v for k, v in dict(accel=10, delay=0.01, kp=10, kv=0.2, friction=0.05).items() if k not in fixed]
    with contextlib.redirect_stdout(io.StringIO()):              # scipy's table of every step
        best, _ = sysid.optimize(params, residual, optimizer="scipy", verbose=False, x_scale=scale, diff_step=0.01, max_iters=40)
    return {k: float(v.value[0]) for k, v in best.items()}


def fit_one(job):
    folder, servo = job
    return fit(load(folder, rf"ins_trot_(thigh|knee)_id{servo}\.csv"))


def show(p):
    return ", ".join(f"{k} {v:.3g}" for k, v in p.items())


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("logs")
    folder = a.parse_args().logs
    first, second = r"_id[1-6]\.csv", r"_id(7|8|9|10|11|12)\.csv"
    train = load(folder, r"ins_trot_(thigh|knee)" + first)
    checks = [("trot, the other six servos", load(folder, r"ins_trot_(thigh|knee)" + second)),
              ("crawl knee targets, 12 servos", load(folder, r"_fin_id\d+_r1\.csv")),
              ("sine +-5 deg, 1-8 Hz", load(folder, r"ins_sine5deg")), ("sine +-15 deg, 0.5-4 Hz", load(folder, r"ins_sine15deg"))]
    if not train or not all(c[1] for c in checks):
        raise SystemExit("logs missing: needs the ins_trot, ins_sine and fin logs of 2026-12-23")
    best = fit(train)
    print(f"fitted on {len(train)} trot logs, J fixed at {J}\n  Isaac assumption: {show(ISAAC)}\n  fitted:           {show(best)}")
    print(f"\nRMS angle error (deg)            Isaac values   fitted\n  {'trot, used for the fit':31s}{np.mean(error(ISAAC, train)):6.2f}   {np.mean(error(best, train)):10.2f}")
    for name, logs in checks:
        print(f"  {name:31s}{np.mean(error(ISAAC, logs)):6.2f}   {np.mean(error(best, logs)):10.2f}")
    print("\none servo at a time (spread between servos)")
    # neighbouring samples of one log share the same error, so the usual confidence interval would be far too narrow;
    # the spread between servos is the honest number
    pairs = (J, J * 25 / best["kp"])
    with ProcessPoolExecutor() as pool:
        soft = [pool.submit(fit, train, inertia, kp=25.0) for inertia in pairs]
        damped = [pool.submit(fit, train, kp=best["kp"], kv=kv) for kv in DAMPING]
        each = list(pool.map(fit_one, [(folder, i) for i in range(1, 13)]))
        soft, damped = [x.result() for x in soft], [x.result() for x in damped]
    for i, p in enumerate(each, 1):
        print(f"  ID {i:2d}: {show(p)}")
    print("  mean +- sd: " + ", ".join(f"{k} {np.mean(v):.3g} +- {np.std(v, ddof=1):.2g}" for k in best for v in [[p[k] for p in each]]))
    print("\ncan these logs tell the rotor inertia? kp, kv and friction scaled with J, everything else equal")
    for inertia in (0.009, 0.018, 0.028):
        s = inertia / J
        p = dict(best, kp=best["kp"] * s, kv=best["kv"] * s, friction=best["friction"] * s)
        print(f"  J {inertia}: error {np.mean(error(p, train, inertia=inertia)):.3f} deg")
    print("\nhow well is the damping known? kv given, everything but kp fitted again")
    for p in damped:
        print(f"  kv {p['kv']:g}: error {np.mean(error(p, train)):.2f} deg, damping ratio {p['kv'] / 2 / math.sqrt(p['kp'] * J):.2f}")
    print("\nand if kp is 25, as in Isaac? everything else fitted again")
    for inertia, p in zip(pairs, soft):
        print(f"  J {inertia:.4f}: error {np.mean(error(p, train, inertia=inertia)):.2f} deg ({show(p)})")


if __name__ == "__main__":
    main()
