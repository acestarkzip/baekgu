#!/usr/bin/env python3
"""Sim-to-sim: a policy trained in Isaac Lab (PhysX) walks in MuJoCo. CPU only, no Isaac Lab, no hardware.

    pip install numpy mujoco
    python3 policy_walk.py eval --policy <export folder>             # table: falls, speed, servo load
    python3 policy_walk.py eval --policy reference                   # baseline: the trot reference with no policy at all
    python3 policy_walk.py gui  --policy <export folder>             # window, driven from the phone page (macOS: mjpython)

<export folder> is what robot/deploy/export_policy.py writes (policy.npz, policy.json); it stays private.
The policy runs through robot/deploy/policy_runtime.py, the code the robot will use.

Two servo models, so a difference can be traced:
    isaac   same assumptions as eval_walk_load.py --armature 0.018 --accel 40 --link_profile --delay_min 2 --delay_max 3
            (PD and rotor inertia at the JOINT, joint range of the URDF). Only the physics engine and the feet differ
    servo   PD, torque limit and rotor inertia on the SERVO side of the D2 linkage, leg stops of baekgu.xml.
            Closer to the robot; Isaac does not have this
Random per robot, as in the Isaac evaluation: delay 40-60 ms, torque +-20 %, zero error +-0.03 rad, observation noise.
A fall = the body touches the floor; the robot is then stood up again, so one robot can fall several times.
"""
import argparse
import math
import multiprocessing
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)] + [str(HERE.parent / p) for p in ("robot/deploy", "robot/deploy/phone")]
import crawl_runtime_check as crc  # noqa: E402
import low_speed_gait_check as base  # noqa: E402
from crawl_gait import JOINTS  # noqa: E402
from policy_runtime import StudentPolicy  # noqa: E402
from servo_map import AXES, STANCE, WORK_RANGE  # noqa: E402

T, N = crc.T, crc.N                              # thigh and knee columns
CASES = (("stop", (0, 0, 0)), ("forward", (0.3, 0, 0)), ("backward", (-0.2, 0, 0)), ("left", (0, 0.15, 0)),
         ("right", (0, -0.15, 0)), ("turn", (0, 0, 0.8)))
LOW, HIGH = np.array([WORK_RANGE[a] for a in AXES] * 4).T
STAND = np.array([STANCE[a] for a in AXES] * 4)
LEFT = np.array([1 if j[0] == "l" else -1 for j in JOINTS[::3]])      # hip angle * LEFT = foot outward
# leg v0.3 (hardware/d2/leg_lf): the hip moves much less than the +-0.707 above, and all joints have hard stops. Only the left
# front leg is drawn; the right side as its mirror image and the same range at the rear are assumptions. Foot outward = +.
V03_HIP, V03_STOPS = (-0.25, 0.35), dict(shoulder=(-0.27, 0.37), thigh=(-0.10, 0.75), knee=(-1.23, -0.265))


def leg_limits(leg="old"):
    """(12, 2) working range of the targets and, for v03, (12, 2) hard stops, in JOINTS order."""
    work = np.c_[LOW, HIGH]
    if leg == "old":
        return work, None
    hip = lambda lo_hi: np.array([sorted(side * np.array(lo_hi)) for side in LEFT])  # noqa: E731
    stops = np.array([V03_STOPS[a] for a in AXES] * 4)
    work[::3], stops[::3] = hip(V03_HIP), hip(V03_STOPS["shoulder"])
    return work, stops


# Servo values that all reproduce the measured no-load logs (README, section 3): only the ratio kp / J is known, not the size.
KP_PER_J, J_RANGE, DAMPING_RATIO = 19500.0, (0.0013, 0.018), (0.08, 0.4)


def servo_pair(u, w):
    """u, w in 0..1 (numbers or arrays) -> rotor inertia J (evenly spread on a log scale), kp, kv."""
    J = J_RANGE[0] * (J_RANGE[1] / J_RANGE[0]) ** u
    kp = KP_PER_J * J
    return J, kp, (DAMPING_RATIO[0] + w * (DAMPING_RATIO[1] - DAMPING_RATIO[0])) * 2 * (kp * J) ** 0.5


NOISE = dict(gyro=0.2, gravity=0.05, q=0.01, qd=1.5)              # Isaac Lab velocity task, uniform +-
CONTROL = 20                                                      # physics steps (1 ms) per policy step
REFERENCE = dict(                                                 # what the policy adds to: pose + trot clock
    obs_terms=[dict(name=n, dim=d, scale=None, clip=None) for n, d in (
        ("base_ang_vel", 3), ("projected_gravity", 3), ("velocity_commands", 3), ("joint_pos", 12), ("joint_vel", 12),
        ("actions", 12), ("gait_phase", 2))],
    obs_joint_names=list(JOINTS), action_joint_names=list(JOINTS), default_joint_pos=[STANCE[a] for a in AXES] * 4,
    obs_default_joint_pos=[STANCE[a] for a in AXES] * 4, action_scale=0.25, raw_limit=1.0, clip=None,
    trot=dict(period=0.5, thigh_swing=0.16, shin_lift=0.4, stand_cmd=0.05, legs=["lf", "rb", "rf", "lb"], max_amp=0.25))


def load_policy(folder):
    if str(folder) != "reference":
        return StudentPolicy(folder)
    import json
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / "policy.json").write_text(json.dumps(REFERENCE))
        np.savez(Path(tmp) / "policy.npz", W0=np.zeros((12, 47)), b0=np.zeros(12))
        return StudentPolicy(tmp)


class Robot:
    """One simulated BAEKGU with its 12 servos. step(command) advances 20 ms."""

    def __init__(self, policy, servo="isaac", seed=0, armature=0.018, accel=40.0, random=True, kp=25.0, kv=0.5, hold=False,
                 model=None, leg="old", pairs=False):
        """policy: export folder, 'reference' or an object with the same methods; model: baekgu.xml with more in its world."""
        import mujoco
        self.mj, self.policy, self.servo, self.rng, self.accel = mujoco, policy if hasattr(policy, "step") else load_policy(policy), servo, np.random.default_rng(seed), accel
        self.m = m = model if model is not None else mujoco.MjModel.from_xml_path(str(HERE / "baekgu/scene.xml"))
        self.d = mujoco.MjData(m)
        self.random, self.hold = random, hold
        work, stops = leg_limits(leg)
        self.low, self.high = work.T
        if pairs:                                    # its own generator: the other random values stay those of the same seed
            armature, kp, kv = servo_pair(*np.random.default_rng((seed, 1)).uniform(size=2))
        self.obs_from = [JOINTS.index(j) for j in self.policy.obs_names]      # policy joint order <- model order
        self.act_to = [self.policy.act_names.index(j) for j in JOINTS]
        knee = m.jnt_dofadr[[m.joint(j).id for j in JOINTS if j.endswith("shin")]]
        m.dof_armature[6:] = armature
        if servo == "servo":
            m.dof_armature[knee], m.tendon_armature[:] = 0.0, armature       # the knee rotor turns with the linkage
            m.actuator_gainprm[:, 0], m.actuator_biasprm[:] = 1.0, 0.0       # crc.drive sends torques
            base.KP, base.KD = kp, kv
            m.actuator_ctrllimited[:] = m.actuator_forcelimited[:] = 0
        elif servo == "isaac":
            m.actuator_ctrllimited[:] = 0
            m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_biasprm[:, 2] = kp, -kp, -kv
            m.jnt_range[1:][T], m.jnt_range[1:][N] = (-0.349, 1.571), (-1.571, -0.227)
        else:
            raise ValueError(servo)
        if stops is not None:
            m.jnt_range[1:] = stops
        _, _, self.A, self.B = base.load_d2()
        self.body_geom, self.floor = m.geom("base").id, m.geom("floor").id
        self.feet = [m.geom(f"{leg}_foot").id for leg in ("lf", "rb", "rf", "lb")]
        self.falls = 0
        self.reset()

    def reset(self):
        r, on = self.rng, self.random
        self.mj.mj_resetDataKeyframe(self.m, self.d, 0)
        q0 = self.d.qpos[7:].copy()
        if on:
            self.d.qpos[7:] = np.clip(q0 * r.uniform(0.8, 1.2, 12), self.low, self.high)
            self.d.qpos[2] += 0.01
        self.mj.mj_forward(self.m, self.d)
        self.zero = r.uniform(-0.03, 0.03, 12) * on
        self.strength = 1 + r.uniform(-0.2, 0.2, 12) * on
        self.lag = int(r.integers(2, 4)) if on else 2
        self.sent = [self.d.qpos[7:].copy()] * (self.lag + 1)
        self.sp, self.spv = self.angles(self.d.qpos[7:]), np.zeros(12)
        self.policy.reset()
        self.t, self.target, self.still = 0.0, q0, 0.0

    def angles(self, q):
        return crc.servo_angles(q) if self.servo == "servo" else np.array(q, float)

    def slopes(self, q):
        """dm/dthigh and dm/dknee of the knee linkage at joint angles q (nearest table point, as in Isaac)."""
        L = crc.LINK
        i = np.clip(np.rint((q[T] - L.th[0]) / (L.th[1] - L.th[0])).astype(int), 0, len(L.th) - 1)
        j = np.clip(np.rint((q[N] - L.kn[0]) / (L.kn[1] - L.kn[0])).astype(int), 0, len(L.kn) - 1)
        return self.A[i, j], self.B[i, j]

    def feel(self):
        """IMU and joint readings with noise: angular velocity, gravity direction, q, qd."""
        d, n = self.d, lambda k, size: self.rng.uniform(-NOISE[k], NOISE[k], size) * self.random
        return (d.sensor("gyro").data + n("gyro", 3), -d.xmat[1].reshape(3, 3)[2] + n("gravity", 3),
                d.qpos[7:] + n("q", 12), d.qvel[6:] + n("qd", 12))

    def step(self, cmd):
        """Returns the servo-side torques (20, 12) of this 20 ms, or None if the robot fell (it is then stood up again)."""
        gyro, gravity, q, qd = self.feel()
        tgt, _ = self.policy.step(gyro, gravity, cmd, q[self.obs_from], qd[self.obs_from], self.t)
        tgt = tgt[self.act_to]
        if self.hold:
            # the trot clock is an input of the policy and never stops, so #6 keeps shuffling at 2 Hz when told to stand;
            # with no command, slide to the plain standing pose in 0.4 s (and back to the policy in 0.1 s)
            self.still = np.clip(self.still + (-0.2 if self.policy.moving(cmd) else 0.05), 0, 1)
            tgt = (1 - self.still) * tgt + self.still * STAND
        self.target = np.clip(tgt, self.low, self.high)        # the robot clips here too (servo_map.clamp_targets)
        self.sent = [self.target + self.zero] + self.sent[:self.lag]
        goal = self.angles(self.sent[self.lag])
        load = np.empty((CONTROL, 12))
        for k in range(CONTROL):
            load[k] = self.servo_step(goal) if self.servo == "servo" else self.joint_step(goal)
            self.mj.mj_step(self.m, self.d)
        self.t += CONTROL * 0.001
        if self.body_down():
            self.falls += 1
            self.reset()
            return None
        return load

    def servo_step(self, goal):
        self.sp, self.spv = base.profile(self.sp, self.spv, goal, self.accel, 0.001)
        return crc.drive(self.m, self.d, self.sp, strength=self.strength)

    def joint_step(self, goal):
        """gait-c018/servo_model.py: acceleration limit on the servo side, PD at the joint, torque-speed limit through the linkage."""
        a, b = self.slopes(self.sp)
        e = goal - self.sp
        e[N] = a * e[T] + b * e[N]
        move, self.spv = base.profile(np.zeros(12), self.spv, e, self.accel, 0.001)
        move[N] = (move[N] - a * move[T]) / b
        self.sp = self.sp + move
        q, qd, tau = self.d.qpos[7:], self.d.qvel[6:], self.d.actuator_force
        a, b = self.slopes(q)
        w = qd.copy()
        w[N] = a * qd[T] + b * qd[N]
        full = base.STALL * self.strength
        lim = full * np.maximum(1 - np.abs(w) / base.VMAX, 0.15)
        knee_servo = np.abs(tau[N] / b)
        lim[T] = np.maximum(lim[T] - np.abs(a) * knee_servo, 0.15 * full[T])
        lim[N] = np.abs(b) * lim[N]
        self.m.actuator_forcerange[:] = np.c_[-lim, lim]
        self.d.ctrl[:] = self.sp
        out = np.array(tau)
        out[N] = tau[N] / b
        out[T] = tau[T] - a * out[N]
        return out

    def touching(self):
        c = self.d.contact
        return {int(g) for pair in c.geom[:self.d.ncon] for g in pair if self.floor in pair}

    def body_down(self):
        return self.body_geom in self.touching()

    def pose(self):
        """x, y, yaw, height, roll, pitch"""
        w, x, y, z = self.d.qpos[3:7]
        return (self.d.qpos[0], self.d.qpos[1], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), self.d.qpos[2],
                math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(np.clip(2 * (w * y - z * x), -1, 1)))


def rollout(job):
    policy, servo, armature, accel, seconds, case, seed, kp, kv, leg, pairs = job
    r = Robot(policy, servo, 1000 * case + seed, armature, accel, kp=kp, kv=kv, leg=leg, pairs=pairs)
    cmd = CASES[case][1]
    v, sq, n, trot, height, q = np.zeros(3), np.zeros(12), 0, 0, 0.0, []
    peak, lifts = np.zeros(4), []                                  # highest point of each step, foot sole above the floor
    for k in range(round((1 + seconds) / 0.02)):                  # the first second is not measured
        load = r.step(cmd)
        if load is None or k < 50:
            r.falls = 0 if k < 50 else r.falls
            peak[:] = 0
            continue
        d = r.d
        R = d.xmat[1].reshape(3, 3)
        v += np.r_[(R.T @ d.qvel[:3])[:2], d.qvel[5]]
        sq += (load ** 2).mean(0)
        feet = [f in r.touching() for f in r.feet]
        trot += feet in ([True, True, False, False], [False, False, True, True])
        height += d.qpos[2]
        up = np.where(feet, 0.0, d.geom_xpos[r.feet, 2] - r.m.geom_size[r.feet, 0])
        lifts += [p for p, u in zip(peak, up) if p > 0 and u == 0]
        peak = np.where(up > 0, np.maximum(peak, up), 0.0)
        q.append(d.qpos[7:].copy())
        n += 1
    q = np.array(q) if n else np.zeros((1, 12))
    n = max(n, 1)
    return dict(case=case, falls=r.falls, v=v / n, sq=sq / n, trot=trot / n, height=height / n, lift=np.median(lifts) * 1000 if lifts else 0.0,
                q=np.r_[np.percentile(q[:, T], (1, 99)), np.percentile(q[:, N], (1, 99)), np.percentile(q[:, ::3] * LEFT, (1, 99))])


def evaluate(a):
    servo = f"every robot another servo with J {J_RANGE[0]}..{J_RANGE[1]}, kp = {KP_PER_J:g} J" if a.pairs else f"rotor inertia {a.armature} kg m^2, kp {a.kp:g}, kv {a.kv:g}"
    print(f"policy {a.policy}, {a.robots} robots x {a.seconds:g} s per command, {servo}, acceleration {a.accel:g} rad/s^2, "
          f"leg {a.leg}; load = worst servo RMS / rated 0.98 N.m; range = 1-99 %; lift = how high a foot goes in a step, median")
    total = {}
    with multiprocessing.Pool(a.jobs) as pool:
        for servo in a.servo.split(","):
            jobs = [(a.policy, servo, a.armature, a.accel, a.seconds, c, s, a.kp, a.kv, a.leg, a.pairs) for c in range(len(CASES)) for s in range(a.robots)]
            got = pool.map(rollout, jobs, chunksize=1)
            print(f"\nservo model: {servo}\ncommand   falls     vx     vy    yaw  height   load  trot   lift   thigh rad       knee rad        hip rad (outward +)")
            for c, (name, cmd) in enumerate(CASES):
                g = [x for x in got if x["case"] == c]
                v, load = np.mean([x["v"] for x in g], 0), np.sqrt(np.mean([x["sq"] for x in g], 0)).max() / base.RATED * 100
                q = np.array([x["q"] for x in g])
                print(f"{name:9s} {sum(x['falls'] for x in g):5d}  {v[0]:+.2f}  {v[1]:+.2f}  {v[2]:+.2f}   {np.mean([x['height'] for x in g]):.3f}  "
                      f"{load:4.0f} %  {np.mean([x['trot'] for x in g]) * 100:3.0f} %  {np.mean([x['lift'] for x in g]):3.0f} mm  {q[:, 0].min():+.2f}..{q[:, 1].max():+.2f}   "
                      f"{q[:, 2].min():+.2f}..{q[:, 3].max():+.2f}   {q[:, 4].min():+.2f}..{q[:, 5].max():+.2f}", flush=True)
            total[servo] = sum(x["falls"] for x in got)
            print(f"falls in total: {total[servo]}")
    return total


def gui(a):
    import mujoco.viewer
    from phone_server import CommandSource, lan_ip, serve
    from supervisor import STOP, Supervisor
    clock = [0.0]                                                 # the phone packets are timed on the simulation clock
    src = CommandSource(clock=lambda: clock[0])
    r = Robot(a.policy, a.servo.split(",")[0], 0, a.armature, a.accel, random=False, kp=a.kp, kv=a.kv, hold=not a.raw_stand, leg=a.leg)
    sup, stop_t = Supervisor([], joint_names=JOINTS), None
    httpd, token = serve(src, a.port)
    try:
        with mujoco.viewer.launch_passive(r.m, r.d, show_left_ui=False, show_right_ui=False) as view:
            print(f"\n이 컴퓨터에서 열기: http://127.0.0.1:{a.port}/?k={token}\n휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{a.port}/?k={token}"
                  "\n조이스틱으로 조종해요. 넘어지거나 멈추면 3초 뒤 다시 서요 (시뮬레이션에서만).\n", flush=True)
            with view.lock():
                view.cam.type, view.cam.trackbodyid = mujoco.mjtCamera.mjCAMERA_TRACKING, 1
                view.cam.distance, view.cam.azimuth, view.cam.elevation = 0.95, 140, -18
            due, said = time.monotonic(), None
            while view.is_running():
                cmd, t_rx, stop = src.latest()
                *_, roll, pitch = r.pose()
                state, use, why = sup.step(now=clock[0], sensor_time=clock[0], roll=roll, pitch=pitch, telemetry={},
                                           q=r.d.qpos[7:].tolist(), target=r.target.tolist(), phone_cmd=cmd, phone_time=t_rx,
                                           phone_stop=stop, phone_cut=src.cut)
                src.set_state(state, why, use)
                if state != said:
                    print(f"{clock[0]:7.1f}s  {state:5s} {why or ''}", flush=True)
                    said = state
                with view.lock():
                    fell = r.step(use) is None
                    if fell:
                        print(f"{clock[0]:7.1f}s  넘어짐: 다시 세웠어요", flush=True)
                    if state == STOP:
                        stop_t = clock[0] if stop_t is None else stop_t
                        if clock[0] - stop_t > 3.0:
                            r.reset()
                            sup.reset()
                            src.clear_stop()
                            stop_t = None
                clock[0] += 0.02
                view.sync()
                due = max(due + 0.02, time.monotonic() - 0.1)
                time.sleep(max(0.0, due - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=("eval", "gui"))
    p.add_argument("--policy", required=True, help="export folder, or 'reference'")
    p.add_argument("--servo", default="isaac,servo", help="isaac, servo or both (the window uses the first)")
    p.add_argument("--armature", type=float, default=0.018, help="rotor inertia, kg m^2 (not measured)")
    p.add_argument("--kp", type=float, default=25.0, help="servo stiffness, N.m/rad; sysid_servo.py says which pairs of kp and inertia fit")
    p.add_argument("--kv", type=float, default=0.5, help="servo damping, N.m.s/rad")
    p.add_argument("--leg", choices=("old", "v03"), default="old", help="joint range: old = training range, v03 = printed leg with its hard stops")
    p.add_argument("--pairs", action="store_true", help="eval: every robot gets another servo that fits the measured logs, instead of --armature --kp --kv")
    p.add_argument("--raw_stand", action="store_true", help="window: leave standing to the policy (#6 then steps in place)")
    p.add_argument("--accel", type=float, default=40.0, help="servo acceleration limit, rad/s^2")
    p.add_argument("--robots", type=int, default=16)
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--jobs", type=int, default=None)
    p.add_argument("--port", type=int, default=8080)
    a = p.parse_args()
    evaluate(a) if a.mode == "eval" else gui(a)


if __name__ == "__main__":
    main()
