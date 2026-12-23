#!/usr/bin/env python3
"""Can the measured STS3215 acceleration (19.5 rad/s^2) carry a slow gait? CPU check, no Isaac Lab, no hardware.

  tracking  trot references of retrains #2-#4 (0.5 s / 0.40 rad) and #5 (0.8 s / 0.30 rad) pushed through the
            acceleration-limited setpoint of gait-c018/servo_model.py (profile_step, same formula)
  accel     what register 85 = 254 may give, and the torque the rotor inertia alone needs
  trot      open-loop trot in MuJoCo (no feedback)
  range     joint angles of the crawl against the leg CAD working range (servo_map.WORK_RANGE)
  crawl     open-loop four-beat crawl at 0.1 m/s in MuJoCo, with servo and calibration errors
  load      servo-side load of both gaits with the body held level by a virtual roll/pitch spring

    pip install numpy mujoco
    python3 low_speed_gait_check.py all

Model: BAEKGU link lengths and hip positions, base + 12 links of 25 g = 2.3 kg, point feet, C018 torque-speed limit,
PD 25 / 0.5, D2 linkage for servo-side torque. Rotor inertia: 0.028 kg m^2 is the STS3215 value in the public SO-ARM100
MuJoCo model (7.4 V version); 0.018 is an upper estimate from our own current log. C018 itself is NOT measured.
Open loop: this is a feasibility check for the reference motion, not a walking result of BAEKGU.
"""
import csv
import math
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
D2 = HERE.parent / "gait-c018/linkage/step_d/linkage_sweep_D2.csv"
sys.path.insert(0, str(HERE.parents[1] / "hardware/deploy"))
from servo_map import WORK_RANGE  # noqa: E402  (one source for the leg CAD working range)

STALL, RATED, VMAX, KP, KD = 2.94, 0.98, 4.71, 25.0, 0.5
L1, L2, YO = 0.130, 0.134, 0.027                        # thigh, shin (to the foot tip), shoulder-to-leg offset (m)
LEGS = ("lf", "rf", "lb", "rb")
HIP = {"lf": (0.090, 0.037), "rf": (0.090, -0.040), "lb": (-0.081, 0.038), "rb": (-0.081, -0.040)}
TX = {"lf": 0.025, "rf": 0.025, "lb": -0.043, "rb": -0.043}
STANCE = (0.35, -0.52)
BACK = ("lf", "lb", "rf", "rb")                          # leg order for walking backward


# ------------------------------------------------------------------ servo setpoint (same rule as profile_step)
def profile(sp, v, target, accel, dt, vmax=5.0):
    """Speed never changes by more than accel * dt, also when the target moves (PR 92 rule)."""
    e, dv = target - sp, accel * dt
    want = np.sign(e) * np.minimum(np.sqrt((0.5 * dv) ** 2 + 2 * accel * np.abs(e)) - 0.5 * dv, vmax)
    new = v + np.clip(want - v, -dv, dv)
    nxt = sp + new * dt
    land = ((target - nxt) * e <= 0) & (np.abs(v) <= dv)       # only if it can stop there within this step
    return np.where(land, target, nxt), np.where(land, 0.0, new)


def tracking():
    print("setpoint vs trot reference (bus delay excluded)")
    for name, period, lift in (("0.5 s / 0.40 rad (#2-#4)", 0.5, 0.40), ("0.8 s / 0.30 rad (#5)", 0.8, 0.30)):
        for accel in (8.7, 19.5, 26, 30, 45, 60):
            sp, v, out, goal = np.zeros(1), np.zeros(1), [], 0.0
            n = int(40 * period / 0.005)
            for k in range(n):
                s = (k * 0.005 / period) % 1.0
                ref = 0.0 if s < 0.5 else -lift * math.sin(math.pi * (s - 0.5) / 0.5)
                if k % 4 == 0:                          # the policy updates the target every 20 ms
                    goal = ref
                sp, v = profile(sp, v, goal, accel, 0.005)
                out.append((s, ref, sp[0]))
            s, ref, got = np.array(out)[n // 2:].T
            stance = s < 0.5
            print(f"  {name:26s} accel {accel:5.1f}: lift reached {-got.min() / lift * 100:4.0f} %, "
                  f"foot still > 25 % lifted during {(-got[stance] > 0.25 * lift).mean() * 100:3.0f} % of its stance time")


def accel():
    reg, a = np.array([50.0, 100.0, 150.0]), np.array([8.7, 14.9, 19.5])     # ID 2, unloaded, 2026-12-22
    c = np.polyfit(1 / reg, 1 / a, 1)
    top, half = 1 / c[1], c[0] / c[1]
    p = np.polyfit(np.log(reg), np.log(a), 1)
    print(f"register 85 = 254: saturating fit {top * 254 / (254 + half):.0f}, power fit {math.exp(np.polyval(p, math.log(254))):.0f}, "
          f"nominal unit (100 step/s^2) {254 * 100 * 2 * math.pi / 4096:.0f} rad/s^2  (extrapolation)")
    for j in (0.018, 0.028):
        print(f"rotor inertia {j}: torque for the rotor alone " + ", ".join(
            f"{x} rad/s^2 -> {j * x:.2f} N.m ({j * x / RATED * 100:.0f} % of rated)" for x in (19.5, 30, 60)))


# ------------------------------------------------------------------ gaits: time -> 12 joint targets
def trot(period, lift, swing, vx=0.3):
    phase = {"lf": 0.0, "rb": 0.0, "rf": 0.5, "lb": 0.5}

    def f(t):
        out = []
        for leg in LEGS:
            s = (t / period + phase[leg]) % 1
            u = (s % 0.5) / 0.5
            w, h = (2 * u - 1, 0.0) if s < 0.5 else (1 - 2 * u, math.sin(math.pi * u))
            on = t > 0
            out += [0.0, STANCE[0] + swing * vx / 0.3 * w * on, STANCE[1] - lift * h * on]
        return out
    return f


def ik(leg, x, y, z):
    yo = YO if leg[0] == "l" else -YO
    x -= TX[leg]
    zp = -math.sqrt(max(y * y + z * z - yo * yo, 1e-9))
    roll = (math.atan2(z, y) - math.atan2(zp, yo) + math.pi) % (2 * math.pi) - math.pi
    c = (min(x * x + zp * zp, (L1 + L2 - 1e-4) ** 2) - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    knee = -math.acos(max(-1.0, min(1.0, c)))
    return [roll, math.atan2(-x, -zp) - math.atan2(L2 * math.sin(knee), L1 + L2 * math.cos(knee)), knee]


def crawl(vx, wz=0.0, period=1.8, height=0.24, duty=0.8, lift=0.015, sway=0.02, lead=0.0, xoff=0.0,
          order=("lb", "lf", "rb", "rf")):
    """One foot in the air at a time; the body sways sideways away from the lifted side."""
    start, sw = {leg: i * 0.25 for i, leg in enumerate(order)}, 1 - duty

    def f(t):
        g, ramp, out = t / period, min(1.0, max(0.0, t / period)), []
        body_y = -sway * ramp * math.sin(2 * math.pi * (g + lead))
        for leg in LEGS:
            s = (g - start[leg] - (0.25 - sw) / 2) % 1
            hx, hy = HIP[leg]
            fx, fy = hx + TX[leg] + xoff, hy + (YO if leg[0] == "l" else -YO)
            if s < sw:
                u = s / sw
                p, h = u - math.sin(2 * math.pi * u) / (2 * math.pi) - 0.5, lift * (1 - math.cos(2 * math.pi * u)) / 2
            else:
                p, h = 0.5 - (s - sw) / duty, 0.0
            stride = ramp * period * duty * p
            out += ik(leg, fx + (vx - wz * fy) * stride - hx, fy + wz * fx * stride - body_y - hy, -height + ramp * h)
        return out
    return f


# ------------------------------------------------------------------ MuJoCo
def model(inertia, mu):
    legs = ""
    for leg in LEGS:
        mass = '<inertial pos="0 0 0" mass="0.025" diaginertia="5e-5 5e-5 5e-5"/>'
        y = YO if leg[0] == "l" else -YO
        legs += (f'<body pos="{HIP[leg][0]} {HIP[leg][1]} 0">{mass}<joint name="{leg}0" axis="1 0 0" range="-.785 .785"/>'
                 f'<body pos="{TX[leg]} {y} 0">{mass}<joint name="{leg}1" axis="0 1 0" range="-.349 1.571"/>'
                 f'<body pos="0 0 -{L1}">{mass}<joint name="{leg}2" axis="0 1 0" range="-1.571 -.227"/>'
                 f'<geom type="sphere" size=".006" pos="0 0 -{L2 - .006}"/></body></body></body>')
    motors = "".join(f'<motor joint="{leg}{k}"/>' for leg in LEGS for k in range(3))
    return f'''<mujoco><compiler angle="radian" inertiafromgeom="false"/>
    <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="50" noslip_iterations="4"/>
    <default><joint limited="true" armature="{inertia}" damping="{KD}"/><geom friction="{mu} .005 .0001" solref=".005 1"/></default>
    <worldbody><geom type="plane" size="20 20 .1"/><body pos="0 0 .27"><freejoint/>
    <inertial pos="0 0 0" mass="2.0" diaginertia=".01 .01 .01"/><geom type="box" size=".14 .05 .035"/>{legs}</body></worldbody>
    <actuator>{motors}</actuator></mujoco>'''


@lru_cache(maxsize=1)
def load_d2():
    rows = list(csv.DictReader(open(D2)))
    th, kn = (np.array(sorted({float(r[k]) for r in rows})) for k in ("q_thigh_rad", "q_knee_rad"))
    a, b = np.zeros((len(th), len(kn))), np.zeros((len(th), len(kn)))
    for r in rows:
        i, j = abs(th - float(r["q_thigh_rad"])).argmin(), abs(kn - float(r["q_knee_rad"])).argmin()
        a[i, j], b[i, j] = float(r["dm_dthigh"]), float(r["dm_dknee"])
    return th, kn, a, b


def servo_side(link, q, tau):
    th, kn, a, b = link
    out = tau.copy()
    for n in range(0, 12, 3):
        i, j = abs(th - q[n + 1]).argmin(), abs(kn - q[n + 2]).argmin()
        out[n + 2] = tau[n + 2] / b[i, j]
        out[n + 1] = tau[n + 1] - a[i, j] * out[n + 2]
    return out


def simulate(gait, acc, inertia=0.02, seconds=15.0, zero_error=None, strength=1.0, mu=0.8, delay_s=0.03, level=0.0):
    """1 s standing, then the gait. Returns None after a fall, else speed (m/s), final yaw (deg, wrapped to +-180),
    worst servo RMS (% of rated)."""
    import mujoco
    link = load_d2()
    m = mujoco.MjModel.from_xml_string(model(inertia, mu))
    d = mujoco.MjData(m)
    err = np.zeros(12) if zero_error is None else np.random.default_rng(zero_error).uniform(-0.03, 0.03, 12)
    q0 = np.array(gait(0.0)) + err
    d.qpos[7:] = q0
    d.qpos[2] = max(L1 * math.cos(q0[n + 1]) + L2 * math.cos(q0[n + 1] + q0[n + 2]) for n in range(0, 12, 3)) + 0.002
    lag = int(round(delay_s * 1000))
    queue, sp, v, cur = [q0] * (lag + 1), q0.copy(), np.zeros(12), q0
    sq, count, start = np.zeros(12), 0, None
    for k in range(int(seconds * 1000)):
        if k % 20 == 0:
            cur = np.array(gait(max(0.0, k * 0.001 - 1.0))) + err
        queue.append(cur)
        sp, v = profile(sp, v, queue.pop(0), acc, 0.001)
        q, qd = d.qpos[7:], d.qvel[6:]
        lim = STALL * strength * np.maximum(1 - np.abs(qd) / VMAX, 0.15)
        d.ctrl[:] = np.clip(KP * (sp - q), -lim + KD * qd, lim + KD * qd)     # damping is implicit in the joint
        tau = d.ctrl - KD * qd
        w, x, y, z = d.qpos[3:7]
        if level:
            roll, pitch = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(np.clip(2 * (w * y - z * x), -1, 1))
            d.xfrc_applied[1, 3:5] = [-level * (roll + 0.05 * d.qvel[3]), -level * (pitch + 0.05 * d.qvel[4])]
        if 1 - 2 * (x * x + y * y) < 0.7 or d.qpos[2] < 0.12:
            return None
        if k >= 2000:
            start = d.qpos[0] if start is None else start
            sq += servo_side(link, q, tau) ** 2
            count += 1
        mujoco.mj_step(m, d)
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return (d.qpos[0] - start) / (seconds - 2), yaw, math.sqrt(sq.max() / count) / RATED * 100


def report(tag, runs):
    ok = [r for r in runs if r]
    text = f"  {tag:46s} upright {len(ok):2d}/{len(runs)}"
    if ok:
        text += (f"  speed {np.mean([r[0] for r in ok]):+.3f} m/s  |yaw| {np.mean([abs(r[1]) for r in ok]):3.0f} deg"
                 f"  worst servo RMS {min(r[2] for r in ok):.0f}-{max(r[2] for r in ok):.0f} % of rated")
    print(text, flush=True)


def trot_open():
    print("open-loop trot at 0.30 m/s, 10 s")
    for name, g in (("0.5 s / 0.40 rad", trot(0.5, 0.40, 0.16)), ("0.8 s / 0.30 rad", trot(0.8, 0.30, 0.25))):
        for a in (19.5, 60, 1e4):
            report(f"{name}, accel {'unlimited' if a > 1e3 else a}", [simulate(g, a, seconds=10)])


def leg_range():
    print("crawl joint targets against the leg CAD working range")
    for name, g in (("forward 0.1", crawl(0.1)), ("backward 0.1", crawl(-0.1, order=BACK)), ("turn 0.3 rad/s", crawl(0.0, 0.3))):
        q = np.array([g(t) for t in np.arange(0, 6, 0.02)]).reshape(-1, 3)
        text, inside = [], True
        for i, axis in ((1, "thigh"), (2, "knee")):
            lo, hi = q[:, i].min(), q[:, i].max()
            inside &= WORK_RANGE[axis][0] <= lo and hi <= WORK_RANGE[axis][1]
            text.append(f"{axis} {lo:+.2f}..{hi:+.2f} (allowed {WORK_RANGE[axis][0]:+.2f}..{WORK_RANGE[axis][1]:+.2f})")
        print(f"  {name:16s} {', '.join(text)}: {'inside' if inside else 'OUTSIDE'}")


def crawl_open():
    # the default crawl settings were picked with zero-error seeds 0-2; these seeds were not used for that
    print("open-loop crawl (period 1.8 s, one foot in the air), 15 s, zero error +-0.03 rad unless noted")
    g, six, twelve = crawl(0.1), range(100, 106), range(100, 112)
    for a in (8.7, 14.9, 19.5, 26):
        report(f"forward 0.1, accel {a}, no error", [simulate(g, a)])
    for a in (8.7, 14.9, 19.5, 26):
        report(f"forward 0.1, accel {a}", [simulate(g, a, zero_error=s) for s in (range(100, 130) if a == 19.5 else twelve)])
    report("  + servo strength 80 %", [simulate(g, 19.5, zero_error=s, strength=0.8) for s in twelve])
    report("  + friction 0.5", [simulate(g, 19.5, zero_error=s, mu=0.5) for s in twelve])
    report("  + delay 40 ms, rotor inertia 0.028", [simulate(g, 19.5, 0.028, zero_error=s, delay_s=0.04) for s in twelve])
    report("forward 0.05", [simulate(crawl(0.05), 19.5, zero_error=s) for s in six])
    report("forward 0.15", [simulate(crawl(0.15), 19.5, zero_error=s) for s in six])
    report("turn 0.3 rad/s", [simulate(crawl(0.0, 0.3), 19.5, zero_error=s) for s in twelve])
    report("backward 0.1, reversed leg order",
           [simulate(crawl(-0.1, order=BACK), 19.5, zero_error=s) for s in twelve])


def load():
    print("servo-side load with the body held level (30 N.m/rad roll/pitch spring), 10 s")
    for j in (0.0, 0.018, 0.028):
        for name, g, a in (("trot 0.5 s, 0.3 m/s, accel 60", trot(0.5, 0.40, 0.16), 60),
                           ("trot 0.8 s, 0.3 m/s, accel 19.5", trot(0.8, 0.30, 0.25), 19.5),
                           ("crawl 1.8 s, 0.1 m/s, accel 19.5", crawl(0.1), 19.5)):
            report(f"rotor inertia {j}: {name}", [simulate(g, a, j, seconds=10, level=30.0)])


if __name__ == "__main__":
    steps = dict(tracking=tracking, accel=accel, trot=trot_open, range=leg_range, crawl=crawl_open, load=load)
    want = sys.argv[1] if len(sys.argv) > 1 else "all"
    if want != "all" and want not in steps:
        sys.exit(__doc__)
    for key, fn in steps.items():
        if want in ("all", key):
            fn()
