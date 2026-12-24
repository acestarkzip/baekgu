#!/usr/bin/env python3
"""BAEKGU headless servo-fit check in the Yertle PyBullet model (no GUI, CPU only).

For each servo preset the robot (simulation/yertle.urdf, mass adjusted for servo weight)
is capped at the servo's stall torque and no-load speed, then runs three tests:
  stand   6 s standing in the default stance
  tripod  lift each leg in turn (3-leg support, closest static stand-in for walking load)
  squat   crouch and stand back up, fast (needs torque AND speed)
It reports pass/fail and the worst joint's peak / RMS torque against the servo's stall
and rated (continuous) torque. Rated margin ~ heat during long walking.

Usage:  python3 servo_sim_headless.py --repo ~/baekgu [--preset C018 C001 ...] [--mass-scale 1.0]
"""
import argparse, math, os, sys
import numpy as np

KGCM = 0.0980665  # kg·cm -> N·m
RPM = 2 * math.pi / 60
# stall kg·cm, rated kg·cm, no-load rpm, weight g  (Feetech spec sheets; C001 speed is an estimate)
PRESETS = {
    "YERTLE":  dict(name="Yertle 원본 시뮬 설정", stall=3.0 / KGCM, rated=None, rpm=10 / RPM, g=63),
    "C018":    dict(name="ST-3215-C018 12V 1:345", stall=30.0, rated=10.0, rpm=45, g=89),
    "C001":    dict(name="ST-3215-C001 7.4V 1:345", stall=19.5, rated=5.0, rpm=45, g=55),
    "C044":    dict(name="ST-3215-C044 7.4V 1:191", stall=16.0, rated=5.2, rpm=86, g=55),
    "C046":    dict(name="ST-3215-C046 7.4V 1:147", stall=14.4, rated=4.8, rpm=106, g=55),
}
BASELINE_SERVO_G = 63  # assumed weight of Yertle's SPT5435LV already inside the URDF masses

def run(repo, preset, mass_scale):
    sys.path.insert(0, os.path.join(repo, "yertle"))
    import pybullet as p
    from learning.yertle_env import YertleEnv, YertleEnvConfig, DEFAULT_STANCE
    tq = preset["stall"] * KGCM
    vmax = preset["rpm"] * RPM
    cfg = YertleEnvConfig(randomize=False, push_interval_steps=0, max_torque=tq)
    env = YertleEnv(cfg); env.reset(seed=0)
    r, J = env._robot, env._joint_indices
    base_m = p.getDynamicsInfo(r, -1)[0]
    extra = 12 * (preset["g"] - BASELINE_SERVO_G) / 1000.0
    for j in [-1] + list(range(p.getNumJoints(r))):
        m = p.getDynamicsInfo(r, j)[0] * mass_scale
        if j == -1:
            m += extra * mass_scale
        p.changeDynamics(r, j, mass=max(m, 0.01))
    total = sum(p.getDynamicsInfo(r, j)[0] for j in [-1] + list(range(p.getNumJoints(r))))
    dt = cfg.sim_timestep
    stance = DEFAULT_STANCE.astype(float)

    def drive(target_fn, seconds, log):
        n = int(seconds / dt)
        for k in range(n):
            tgt = target_fn(k * dt)
            for idx, j in enumerate(J):
                p.setJointMotorControl2(r, j, p.POSITION_CONTROL, targetPosition=float(tgt[idx]),
                                        force=tq, positionGain=cfg.position_gain, maxVelocity=vmax)
            p.stepSimulation()
            st = p.getJointStates(r, J)
            log.append([abs(s[3]) for s in st])
            pos, orn = p.getBasePositionAndOrientation(r)
            rpy = p.getEulerFromQuaternion(orn)
            if pos[2] < cfg.min_base_height or max(abs(rpy[0]), abs(rpy[1])) > cfg.max_tilt:
                return False, pos[2]
        return True, p.getBasePositionAndOrientation(r)[0][2]

    results = {}
    drive(lambda t: stance, 1.0, [])  # settle
    log = []; ok, h = drive(lambda t: stance, 6.0, log); results["stand"] = (ok, h, np.array(log))
    if ok:
        log = []; ok_all = True
        for leg in range(4):
            def lift(t, leg=leg):
                tgt = stance.copy(); a = min(1.0, t / 0.4) if t < 1.2 else max(0.0, 1 - (t - 1.2) / 0.4)
                tgt[leg * 3 + 1] += 0.35 * a; tgt[leg * 3 + 2] += 0.5 * a  # fold leg up
                # lean body away from lifted leg using the shoulder joints
                for o in range(4):
                    tgt[o * 3] += (0.12 if leg in (0, 2) else -0.12) * min(1.0, t / 0.4)
                return tgt
            ok, h = drive(lift, 2.0, log); ok_all &= ok
            if not ok: break
            drive(lambda t: stance, 0.5, log)
        results["tripod"] = (ok_all, h, np.array(log))
        log = []
        def squat(t):
            s = 0.5 * (1 - math.cos(2 * math.pi * t / 0.8))  # 0.8 s down+up
            tgt = stance.copy()
            for o in range(4):
                tgt[o * 3 + 1] -= 0.35 * s; tgt[o * 3 + 2] += 0.55 * s
            return tgt
        ok, h = drive(squat, 4.0, log); results["squat"] = (ok, h, np.array(log))
    env.close(); sys.path.pop(0)
    return total, tq, results

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True, help="path to the baekgu repository")
    ap.add_argument("--preset", nargs="*", default=list(PRESETS))
    ap.add_argument("--mass-scale", type=float, default=1.0, help="extra payload factor, e.g. 1.2")
    a = ap.parse_args()
    for key in a.preset:
        pr = PRESETS[key]
        total, tq, res = run(a.repo, pr, a.mass_scale)
        rated = pr["rated"] * KGCM if pr["rated"] else None
        print(f"\n## {pr['name']}  (stall {tq:.2f} N·m, rated {rated if rated is None else round(rated, 2)} N·m, "
              f"{pr['rpm']:.0f} rpm, robot {total:.2f} kg)")
        for test in ("stand", "tripod", "squat"):
            if test not in res:
                print(f"  {test:7s} SKIP (이전 시험 실패)"); continue
            ok, h, log = res[test]
            if log.size == 0:
                print(f"  {test:7s} {'PASS' if ok else 'FAIL'}"); continue
            peak = log.max(); rms = np.sqrt((log ** 2).mean(axis=0)).max()
            sat = (log >= 0.98 * tq).mean() * 100
            heat = f"  RMS/rated {rms / rated * 100:5.0f}%" if rated else ""
            print(f"  {test:7s} {'PASS' if ok else 'FAIL'}  peak {peak:4.2f} N·m ({peak / tq * 100:3.0f}% stall)  "
                  f"RMS {rms:4.2f} N·m{heat}  saturated {sat:4.1f}%")
    print("\n읽는 법: FAIL = 넘어짐. RMS/rated 100% 이상이면 연속 사용 시 과열 가능성이 높아요. saturated가 크면 토크가 모자라요.")

if __name__ == "__main__":
    main()
