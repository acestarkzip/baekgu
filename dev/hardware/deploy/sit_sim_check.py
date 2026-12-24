#!/usr/bin/env python3
"""What happens when the supervisor stops the robot: torque cut at once vs SIT then torque off.
CPU simulation (MuJoCo) with the real supervisor.py in the loop; nothing here touches hardware.

  pip install mujoco numpy
  python3 dev/hardware/deploy/sit_sim_check.py

Model (simplified, not BAEKGU measurements): base box + 25 g links, 2.3 kg; servo torque from the STS3215
12 V parameters identified by Rhoban BAM (github.com/Rhoban/bam, params/feetech_sts3215_12V/m1.json);
the D2 knee linkage as a constant ratio at the stance (dm/dthigh 0.77, dm/dknee 1.0); torque off = no motor
torque, friction only. No policy: the reference slow trot (0.8 s) with an external torque holding the body level
while walking, removed when lowering or after the stop. "stops" = joint limits at the provisional PR 31 stop
angles (not designed yet). Use it to compare the two ways of stopping, not to predict the real fall.
"""
import math

import mujoco
import numpy as np

from supervisor import STOP, Supervisor

KT, R_OHM, ARMATURE, FRICTION, VISCOUS, GAIN, V_MAX = 2.2262, 4.0618, 0.02798, 0.2, 0.0385, 0.166 * 1.0438 * 32, 4.94
A, B, ACCEL, STANCE = 0.77, 1.0, 19.5, (0.0, 0.35, -0.52)
LEGS = [("lf", 0.090, 0.037, 0.025, 0.027), ("rf", 0.090, -0.040, 0.025, -0.027),
        ("lb", -0.081, 0.038, -0.043, 0.027), ("rb", -0.081, -0.040, -0.043, -0.027)]     # URDF origins
NAMES = [f"{leg[0]}_{j}" for leg in LEGS for j in ("shoulder", "thigh", "shin")]
PHASE = np.array([0.0, 0.5, 0.5, 0.0])
TO_SERVO = np.kron(np.eye(4), np.array([[1, 0, 0], [0, 1, 0], [0, A, B]]))
TELEMETRY = {i: dict(temp=35, volt=12.0, load_pct=20.0) for i in range(1, 13)}


def model(stops, mu, com_x):
    servo = f'armature="{ARMATURE}" frictionloss="{FRICTION}" damping="{VISCOUS}"'
    lim = ('range="-0.07 0.72"', 'range="-1.22 -0.28"') if stops else ("", "")
    link = '<inertial pos="0 0 0" mass="0.025" diaginertia="5e-5 5e-5 5e-5"/>'
    legs = "".join(f'''<body pos="{x} {y} 0">{link}<joint name="{n}_shoulder" axis="1 0 0" {servo}/>
      <body pos="{tx} {ty} 0">{link}<joint name="{n}_thigh" axis="0 1 0" {servo} {lim[0]}/>
      <body pos="0 0 -0.13">{link}<joint name="{n}_shin" axis="0 1 0" {lim[1]}/>
      <geom type="sphere" size="0.006" pos="0 {math.copysign(0.006, ty)} -0.128" friction="{mu} 0.005 0.0001"/>
      </body></body></body>''' for n, x, y, tx, ty in LEGS)
    knees = "".join(f'<fixed name="{l[0]}" {servo}><joint joint="{l[0]}_thigh" coef="{A}"/>'
                    f'<joint joint="{l[0]}_shin" coef="{B}"/></fixed>' for l in LEGS)
    motors = "".join(f'<motor joint="{l[0]}_shoulder"/><motor joint="{l[0]}_thigh"/><motor tendon="{l[0]}"/>' for l in LEGS)
    return mujoco.MjModel.from_xml_string(f'''<mujoco><compiler angle="radian" autolimits="true"/>
      <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10"/><worldbody>
      <geom type="plane" size="5 5 0.1" friction="{mu} 0.005 0.0001"/>
      <body name="base" pos="0 0 0.2545"><freejoint/><inertial pos="{com_x} 0 0" mass="2.0" diaginertia="0.01 0.01 0.01"/>
      <geom type="box" size="0.17 0.055 0.02" pos="0 0 -0.027"/>{legs}</body></worldbody>
      <tendon>{knees}</tendon><actuator>{motors}</actuator></mujoco>''')


def slow_trot(t, vx):
    s = (t / 0.8 + PHASE) % 1.0
    stance, u = s < 0.5, (s % 0.5) / 0.5
    q = np.array(STANCE * 4)
    q[1::3] += min(0.25 * vx / 0.30, 0.25) * np.where(stance, 2 * u - 1, 1 - 2 * u)
    q[2::3] -= np.where(stance, 0.0, 0.30 * np.sin(math.pi * u))
    return q


def run(sit, stops, mu, seed):
    rng = np.random.default_rng(seed)
    m = model(stops, mu, rng.uniform(-0.006, 0.002))
    d = mujoco.MjData(m)
    q0 = np.array(STANCE * 4)
    d.qpos[7:] = q0
    base, dt = m.body("base").id, m.opt.timestep
    sup = Supervisor(range(1, 13), joint_names=NAMES)
    target, sp, spv = q0, TO_SERVO @ q0, np.zeros(12)
    press, t_off, log = 3.0 + rng.uniform(0, 0.8), None, []
    for i in range(int(8.0 / dt)):
        t = i * dt
        if t_off is None and i % round(0.02 / dt) == 0:
            rot = d.xmat[base].reshape(3, 3)
            state, cmd, _ = sup.step(now=t, sensor_time=t, roll=math.atan2(rot[2, 1], rot[2, 2]), pitch=-math.asin(rot[2, 0]),
                                     telemetry=TELEMETRY, q=d.qpos[7:].tolist(), target=target.tolist(),
                                     phone_cmd=(0.25 if t > 1 else 0.0, 0, 0), phone_time=t,
                                     phone_stop=bool(t >= press), phone_cut=bool(t >= press and not sit))
            if state == STOP:
                t_off = t
            elif sup.sit_target:
                target = np.array(sup.sit_target)
            else:
                target = slow_trot(t - 1, cmd[0]) if cmd[0] > 0.05 else q0
        d.xfrc_applied[base] = 0
        d.ctrl[:] = 0
        if t_off is None:
            e = TO_SERVO @ target - sp                       # servo motion profile: acceleration and speed caps
            want = np.sign(e) * np.minimum(np.sqrt(2 * ACCEL * np.abs(e)), V_MAX)
            spv = spv + np.clip(want - spv, -ACCEL * dt, ACCEL * dt)
            sp = sp + spv * dt
            volt = 12 * np.clip(GAIN * (sp - TO_SERVO @ d.qpos[7:]), -0.97, 0.97)
            d.ctrl[:] = KT * (volt - KT * (TO_SERVO @ d.qvel[6:])) / R_OHM
            if not sup.sit_target:                           # stands in for the policy while walking
                tilt = 2 * d.qpos[4:7] * np.sign(d.qpos[3])
                d.xfrc_applied[base, 3:] = d.xmat[base].reshape(3, 3) @ (-8 * tilt - 0.6 * d.qvel[3:6])
        mujoco.mj_step(m, d)
        if t_off is not None:
            up = 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2)
            log.append((d.qpos[2], d.qvel[2], math.degrees(math.acos(max(-1.0, min(1.0, up))))))
    log = np.array(log)
    return t_off - press, log[0, 0] * 1e3, log[-1, 0] * 1e3, -log[:, 1].min(), log[:, 2].max()


if __name__ == "__main__":
    print("2.3 kg, stop pressed while walking at 0.25 m/s, 12 runs each (floor friction 0.6-1.1, COM and press time varied)")
    for stops in (True, False):
        for sit in (False, True):
            r = np.array([run(sit, stops, mu, s) for s, mu in enumerate(np.linspace(0.6, 1.1, 12))])
            print(f"{'leg stops   ' if stops else 'no leg stops'} {'SIT, then off' if sit else 'cut at once  '}: "
                  f"torque off after {np.median(r[:, 0]):.2f} s, hip height {r[:, 1].mean():.0f} -> {r[:, 2].mean():.0f} mm, "
                  f"fastest drop {r[:, 3].max():.2f} m/s, largest tilt {r[:, 4].max():.0f} deg, "
                  f"upside down {int((r[:, 4] > 90).sum())}/{len(r)}", flush=True)
