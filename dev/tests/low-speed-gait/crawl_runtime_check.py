#!/usr/bin/env python3
"""The robot-side crawl in the loop: phone command -> supervisor.py -> crawl_gait.py -> clamp -> encoder counts (servo_map.py)
-> simulated servos. CPU simulation (MuJoCo), nothing here touches hardware and nothing here is Isaac Lab.

    pip install numpy mujoco
    python3 crawl_runtime_check.py all            # about 10 minutes on 2 cores; or one of the names below
      demo      stand, forward, backward, turn left and right, forward + turn, STOP button
      joystick  random commands that change every 0.3-1.5 s, STOP button at a random moment
      lost      phone link lost while walking: stand, then sit after 10 s
      slow      some servos stay at the factory acceleration (a lost write of register 41)
      cap       torque limit register at 40 % and 50 %
      body      body_state.py in the loop: false stops, a servo that heats up, a joint that jams (with and without it).
                Servo load is |torque| / stall torque here; what the real load register shows under a leg is NOT measured

Differences to low_speed_gait_check.py: the knee servo drives the knee through the D2 linkage table, and everything that
belongs to the servo acts on the SERVO side: encoder counts, acceleration and speed profile, PD, torque-speed curve and
rotor inertia (tendon armature, so thigh and knee are coupled as on the robot). Servo data: tracking of the crawl targets
measured unloaded on 2026-12-23 (43-52 rad/s^2, delay 40-45 ms, dev/tests/servo-arrival). NOT measured: rotor inertia
(0.018 is an estimate), gains, load behaviour. Point feet, placeholder body inertia, rigid legs, flat floor.
"""
import math
import multiprocessing
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "hardware/deploy")]
import low_speed_gait_check as base  # noqa: E402
from body_state import BodyState  # noqa: E402
from crawl_gait import JOINTS, LEGS, CrawlController, crawl_limits  # noqa: E402
from servo_map import AXES, STANCE, Cal, K, Linkage, ServoMap, clamp_targets  # noqa: E402
from supervisor import SIT, STOP, Supervisor  # noqa: E402

T, N = np.arange(1, 12, 3), np.arange(2, 12, 3)          # thigh and knee columns
LINK = Linkage()
MAP = ServoMap({(leg, axis): Cal(2048, 1, STANCE[axis]) for leg in LEGS for axis in AXES}, LINK)
REF = np.array([STANCE["shoulder"], STANCE["thigh"], LINK.m0] * 4)       # servo angle at count 2048
ACCEL, DELAY, INERTIA = 47.0, 0.042, 0.018


def model(inertia, mu):
    import mujoco
    s = base.model(inertia, mu).replace(f'damping="{base.KD}"', 'damping="0"')      # servo damping is in the PD below
    for leg in LEGS:                                      # the knee rotor turns with the linkage, not with the joint
        s = s.replace(f'<joint name="{leg}2"', f'<joint name="{leg}2" armature="0"')
    knee = "".join(f'<fixed name="{leg}" armature="{inertia}"><joint joint="{leg}1" coef="1"/><joint joint="{leg}2" coef="1"/></fixed>'
                   for leg in LEGS)
    return mujoco.MjModel.from_xml_string(s.replace("<actuator>", f"<tendon>{knee}</tendon><actuator>"))


def servo_angles(q):
    u = np.array(q, float)
    u[N] = LINK.motor(np.clip(u[T], LINK.th[0], LINK.th[-1]), np.clip(u[N], LINK.kn[0], LINK.kn[-1]))
    return u


def drive(m, d, sp, cap=None, on=True, strength=1.0):
    """One 1 ms step of the 12 servos towards the servo angles sp: sets the joint torques, returns the servo torques.
    on=False: torque OFF, only the servo damping is left."""
    q, qd = d.qpos[7:], d.qvel[6:]
    i = np.clip(np.rint((q[T] - LINK.th[0]) / (LINK.th[1] - LINK.th[0])).astype(int), 0, len(LINK.th) - 1)
    j = np.clip(np.rint((q[N] - LINK.kn[0]) / (LINK.kn[1] - LINK.kn[0])).astype(int), 0, len(LINK.kn) - 1)
    _, _, A, B = base.load_d2()
    a, b = A[i, j], B[i, j]
    u, us = servo_angles(q), qd.copy()
    us[N] = a * qd[T] + b * qd[N]
    lim = base.STALL * strength * np.maximum(1 - np.abs(us) / base.VMAX, 0.15)
    if cap is not None:
        lim = np.minimum(lim, cap * base.STALL)
    tau = np.clip(base.KP * (sp - u) * on - base.KD * us, -lim, lim)
    d.ctrl[:] = tau
    d.ctrl[T] = tau[T] + a * tau[N]
    d.ctrl[N] = b * tau[N]
    m.wrap_prm[0::2], m.wrap_prm[1::2] = a, b
    return tau


def simulate(script, seconds, seed, accel=ACCEL, delay=DELAY, inertia=INERTIA, slow=0.0, cap=None,
             body=False, heat=None, jam=None):
    """script(t) -> (command, phone alive, STOP pressed). Returns a dict; 'fell' is None if it stayed upright.
    body: use body_state.py. heat: (joint, start s, C per s). jam: the time after which one random leg joint is stuck."""
    import mujoco
    rng = np.random.default_rng(seed)
    m = model(inertia, rng.uniform(0.5, 0.9))
    d = mujoco.MjData(m)
    zero = rng.uniform(-0.03, 0.03, 12)                                   # calibration error at each servo (rad)
    acc = accel * rng.uniform(0.92, 1.1, 12)
    if slow:
        acc[rng.permutation(12)[:max(1, round(12 * slow))]] = 8.5        # as measured when 41 was not in effect
    sup, gait = Supervisor(range(1, 13), crawl_limits(), joint_names=JOINTS), CrawlController()
    telemetry = {i: dict(temp=35, volt=12.0, load_pct=20.0) for i in range(1, 13)}
    q0 = np.array([STANCE[a] for a in AXES] * 4)
    gait.start_from(q0)
    feel, care, load = BodyState(JOINTS) if body else None, None, np.zeros(12)
    jam_dof = 6 + int(rng.choice(np.r_[T, N])) if jam else None
    if jam:
        jam += rng.uniform(0, 1.8)                                        # any moment of the gait
    d.qpos[7:], d.qpos[2] = q0, 0.256
    goal = servo_angles(q0) + zero
    sp, spv, queue = goal.copy(), np.zeros(12), [goal] * (int(round(delay * 1000)) + 1)
    target, alive_t, states, cut, sq, n, tilt_max = q0.tolist(), 0.0, [], 0.0, np.zeros(12), 0, 0.0
    for k in range(int(seconds * 1000)):
        t = k * 0.001
        w, x, y, z = d.qpos[3:7]
        roll, pitch = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(np.clip(2 * (w * y - z * x), -1, 1))
        tilt_max = max(tilt_max, abs(roll), abs(pitch))
        if d.qpos[2] < 0.12 or max(abs(roll), abs(pitch)) > 0.6:
            return dict(fell=t, states=states, jam=jam)
        if k % 20 == 0:
            cmd, alive, stop = script(t)
            alive_t = t if alive else alive_t
            if feel:
                hot = {JOINTS.index(heat[0]) + 1: 35 + max(0.0, t - heat[1]) * heat[2]} if heat else {}
                telemetry = {i: dict(temp=hot.get(i, 35), volt=12.0, load_pct=load[i - 1]) for i in range(1, 13)}
                care = feel.update(telemetry, t, q=d.qpos[7:].tolist(), target=target)
            state, use, why = sup.step(now=t, sensor_time=t, roll=roll, pitch=pitch, telemetry=telemetry,
                                       q=d.qpos[7:].tolist(), target=target, phone_cmd=cmd, phone_time=alive_t,
                                       phone_stop=stop, **(dict(slow=care.slow, rest=care.rest) if care else {}))
            if not states or states[-1][1] != state:
                states.append((round(t, 2), state, why))
            if state == STOP:
                break
            want = sup.sit_target or gait.step(use)
            safe, over = clamp_targets(dict(zip(JOINTS, want)))
            cut = max([cut] + [abs(v) for v in over.values()])
            target = [safe[j] for j in JOINTS]
            counts = MAP.to_counts(safe)
            goal = REF + (np.array([counts[j] for j in JOINTS]) - 2048) / K + zero
        queue.append(goal)
        sp, spv = base.profile(sp, spv, queue.pop(0), acc, 0.001)
        tau = drive(m, d, sp, cap)
        load = tau / base.STALL * 100
        if jam and t >= jam:
            m.dof_damping[jam_dof] = 200.0
        sq += tau ** 2
        n += 1
        mujoco.mj_step(m, d)
    return dict(fell=None, states=states, jam=jam, cut=cut, load=math.sqrt(sq.max() / n) / base.RATED * 100,
                tilt=math.degrees(tilt_max), x=d.qpos[0], end=round(t, 2))


# ------------------------------------------------------------------ what the person does on the phone
def timeline(*parts):
    """(seconds, command) pieces; after the last one the STOP button is pressed."""
    def f(t):
        for length, cmd in parts:
            if t < length:
                return cmd, True, False
            t -= length
        return (0.0, 0.0, 0.0), True, True
    return f, sum(p[0] for p in parts) + 8.0


def demo(seed):
    o = (0.0, 0.0, 0.0)
    return timeline((3, o), (7, (0.3, 0, 0)), (3, o), (7, (-0.3, 0, 0)), (3, o), (6, (0, 0, 0.8)), (6, (0, 0, -0.8)),
                    (6, (0.3, 0, 0.8)), (5, (-0.3, 0, 0)))         # full stick: supervisor and gait limit it


def joystick(seed):
    rng, parts = np.random.default_rng(1000 + seed), [(3, (0.0, 0.0, 0.0))]
    while sum(p[0] for p in parts) < 25:
        parts.append((rng.uniform(0.3, 1.5), tuple(rng.uniform(-1, 1, 3) * (0.3, 0.15, 0.8))))
    return timeline(*parts)


def lost(seed):
    t_lost = 5 + np.random.default_rng(2000 + seed).uniform(0, 1.8)
    return (lambda t: ((0.3, 0.0, 0.0), t < t_lost, False)), t_lost + 20


def walk(seed):
    return timeline((3, (0.0, 0.0, 0.0)), (9, (0.3, 0, 0)), (3, (0.0, 0.0, 0.0)), (8, (-0.3, 0, 0)))


CASES = {
    "demo": [("demo", demo, {}), ("demo, inertia 0.028, delay 60 ms", demo, dict(inertia=0.028, delay=0.06)),
             ("demo, acceleration 19.5", demo, dict(accel=19.5))],
    "joystick": [("random joystick", joystick, {})],
    "lost": [("phone lost while walking", lost, {})],
    "slow": [(f"{round(12 * s)} of 12 servos at 8.5 rad/s^2", walk, dict(slow=s)) for s in (1 / 12, 0.25, 0.67)],
    "cap": [(f"demo, torque limit {round(c * 100)} %", demo, dict(cap=c)) for c in (0.5, 0.4)],
}

LONG = lambda seed: timeline((3, (0.0, 0.0, 0.0)), (30, (0.3, 0, 0)))  # noqa: E731
CASES["body"] = [("body state on, demo", demo, dict(body=True)), ("body state on, random joystick", joystick, dict(body=True)),
                 ("body state on, torque limit 40 %", demo, dict(body=True, cap=0.4)),
                 ("one knee heats 1 C/s", LONG, dict(body=True, heat=("rb_shin", 5.0, 1.0))),
                 ("joint jams, body state off", walk, dict(jam=5.0)), ("joint jams, body state on", walk, dict(jam=5.0, body=True))]


def job(a):
    case, k, seed = a
    script, seconds = CASES[case][k][1](seed)
    return (case, k), simulate(script, seconds, seed, **CASES[case][k][2])


def main():
    want = sys.argv[1] if len(sys.argv) > 1 else "all"
    runs = int(sys.argv[2]) if len(sys.argv) > 2 else 20
    if want != "all" and want not in CASES:
        sys.exit(__doc__)
    jobs = [(c, k, s) for c in CASES if want in ("all", c) for k in range(len(CASES[c])) for s in range(runs)]
    with multiprocessing.Pool() as pool:
        out = {}
        for key, r in pool.imap(job, jobs):
            out.setdefault(key, []).append(r)
            if len(out[key]) == runs:
                ok = [x for x in out[key] if x["fell"] is None]
                done = [x for x in ok if x["states"][-1][1] == STOP and any(s[1] == SIT for s in x["states"])]
                line = f"{CASES[key[0]][key[1]][0]:38s} upright {len(ok):2d}/{runs}, sat down and stopped {len(done):2d}/{runs}"
                if ok:
                    line += (f"; largest tilt {max(x['tilt'] for x in ok):.0f} deg, servo RMS up to {max(x['load'] for x in ok):.0f} % "
                             f"of rated, targets cut by up to {max(x['cut'] for x in ok):.3f} rad")
                print(line, flush=True)
                why = [next((s for s in x["states"] if s[1] in (SIT, STOP)), None) for x in out[key]]
                if key[0] == "body" and not out[key][0]["jam"]:
                    print("   first stop reasons:", sorted({w[2] for w in why if w}), "at", f"{min(w[0] for w in why if w):.1f} s or later")
                if out[key][0]["jam"]:
                    late = sorted(w[0] - x["jam"] for w, x in zip(why, out[key]) if w and w[2] != "휴대폰 정지 버튼")
                    print(f"   noticed {len(late)}/{runs}" + (f", median {np.median(late):.2f} s, slowest {late[-1]:.2f} s after the jam" if late else ""))
                if key[0] == "lost":
                    s = ok[0]["states"] if ok else []
                    print("   first run:", " -> ".join(f"{b} at {a} s" for a, b, _ in s))


if __name__ == "__main__":
    main()
