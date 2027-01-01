#!/usr/bin/env python3
"""1호기 로봇용 코드를 통째로 돌리는 시험: 휴대폰 명령 -> supervisor -> unit1.Crawl -> 범위 자르기 -> 엔코더 값 -> 가상 서보.
MuJoCo CPU 시뮬레이션이고 실물은 건드리지 않는다.

    pip install numpy mujoco
    python3 unit1_runtime_check.py              # 표 전체 (조건마다 20번, 2코어에서 10분쯤)
    python3 unit1_runtime_check.py --runs 4     # 빠르게

crawl_runtime_check.py의 1호기판이다. 몸은 weight_test.py의 모델, 서보 힘은 40 %로 제한한다. 서보 강성과 관성은 재지 않았으므로
무부하 실측 기록과 맞는 짝 세 개(mujoco_sim/README.md 3절)를 모두 쓴다. 빠진 것: 기어 마찰, 유격, 휨, 발열, 부품끼리의 충돌.
"""
import argparse
import math
import multiprocessing
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "robot/deploy")]
import unit1  # noqa: E402
import weight_test as w  # noqa: E402
from crawl_gait import JOINTS, LEGS  # noqa: E402
from crawl_runtime_check import timeline  # noqa: E402
from low_speed_gait_check import RATED, STALL, VMAX, profile  # noqa: E402
from servo_map import AXES, Cal, K  # noqa: E402
from supervisor import SIT, STOP  # noqa: E402

T, N = w.T, w.N
PAIRS = {"무름": (25.0, 0.0013, 0.12), "중간": (176.0, 0.009, 1.0), "단단함": (352.0, 0.018, 2.0)}      # kp, 관성, 감쇠
MAP = unit1.servo_map({(leg, a): Cal(2048, 1, unit1.STANCE[a]) for leg in LEGS for a in AXES})
REF = np.array([unit1.STANCE["shoulder"], unit1.STANCE["thigh"], unit1.Linkage.m0] * 4)      # 엔코더 2048의 서보 각도


def demo():
    o, full = (0.0, 0.0, 0.0), 1.0                      # 조이스틱을 끝까지 민다: 감시기와 걸음이 줄여야 한다
    return timeline((3, o), (8, (full, 0, 0)), (3, o), (8, (-full, 0, 0)), (3, o), (6, (0, 0, full)), (6, (0, 0, -full)),
                    (5, (full, 0, full)))


def simulate(seed, pair="중간", total=2.6, lift=None, script=None):
    """한 번의 시연. 결과 dict: fell(넘어진 시각), 끝 상태, 서보 부하, 발이 뜬 높이."""
    import mujoco
    kp, inertia, kd = PAIRS[pair]
    cap = unit1.TORQUE_LIMIT / 1000 * STALL
    w.INERTIA = inertia
    rng = np.random.default_rng(seed)
    m = mujoco.MjModel.from_xml_string(w.mjcf(total, mu=rng.uniform(0.5, 0.9)))
    w.no_shin_rotor(m)
    d = mujoco.MjData(m)
    zero, acc = rng.uniform(-0.03, 0.03, 12), w.ACCEL * rng.uniform(0.92, 1.1, 12)
    (phone, seconds), sup, gait = script or demo(), unit1.supervisor(), unit1.Crawl()
    if lift is not None:
        gait.LIFT = lift
    foot = [m.geom(f"{leg}_foot").id for leg in LEGS]
    telemetry = {i: dict(temp=35, volt=12.0, load_pct=20.0) for i in range(1, 13)}
    q0 = np.array([unit1.STANCE[a] for a in AXES] * 4)
    gait.start_from(q0)

    def servo(q):
        u = np.array(q, float)
        u[N] = w.knee_servo(u[T], u[N])
        return u

    d.qpos[2], d.qpos[7:] = 0.232, q0
    goal = servo(q0) + zero
    sp, spv, queue = goal.copy(), np.zeros(12), [goal] * (int(w.DELAY * 1000) + 1)
    target, alive_t, states, cut, sq, n, tilt_max = q0.tolist(), 0.0, [], 0.0, np.zeros(12), 0, 0.0
    lifts, high, last = [], np.zeros(4), 0
    for k in range(int(seconds * 1000)):
        t = k * 0.001
        a, x, y, z = d.qpos[3:7]
        roll, pitch = math.atan2(2 * (a * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(np.clip(2 * (a * y - z * x), -1, 1))
        tilt_max = max(tilt_max, abs(roll), abs(pitch))
        if d.qpos[2] < 0.12 or max(abs(roll), abs(pitch)) > 0.6:
            return dict(fell=t, states=states)
        if k % 20 == 0:
            cmd, alive, stop = phone(t)
            alive_t = t if alive else alive_t
            state, use, why = sup.step(now=t, sensor_time=t, roll=roll, pitch=pitch, telemetry=telemetry, q=d.qpos[7:].tolist(),
                                       target=target, phone_cmd=cmd, phone_time=alive_t, phone_stop=stop)
            if not states or states[-1][1] != state:
                states.append((round(t, 2), state, why))
            if state == STOP:
                break
            safe, over = unit1.clamp_targets(dict(zip(JOINTS, sup.sit_target or gait.step(use))))
            cut = max([cut] + [abs(v) for v in over.values()])
            target = [safe[j] for j in JOINTS]
            counts = MAP.to_counts(safe)
            goal = REF + (np.array([counts[j] for j in JOINTS]) - 2048) / K + zero
        queue.append(goal)
        sp, spv = profile(sp, spv, queue.pop(0), acc, 0.001)
        q, qd = d.qpos[7:], d.qvel[6:]
        s1, s2 = w.slopes(q[T], q[N])
        us = qd.copy()
        us[N] = s1 * qd[T] + s2 * qd[N]
        lim = np.minimum(STALL * np.maximum(1 - np.abs(us) / VMAX, 0.15), cap)
        tau = np.clip(kp * (sp - servo(q)) - kd * us, -lim, lim)
        d.ctrl[:] = tau
        d.ctrl[T], d.ctrl[N] = tau[T] + s1 * tau[N], s2 * tau[N]
        m.wrap_prm[0::2], m.wrap_prm[1::2] = s1, s2
        mujoco.mj_step(m, d)
        sq += tau ** 2
        n += 1
        if gait.amount >= 1.0:                          # 걷는 동안 한 주기마다 발마다 가장 높이 뜬 값
            high = np.maximum(high, d.geom_xpos[foot, 2] - w.FOOT)
            if k - last >= 1800:
                lifts += list(high)
                high, last = np.zeros(4), k
        else:
            high, last = np.zeros(4), k
    return dict(fell=None, states=states, cut=math.degrees(cut), rms=math.sqrt(sq.max() / n) / RATED * 100,
                tilt=math.degrees(tilt_max), lift=float(np.median(lifts)) * 1000 if lifts else math.nan)


def job(a):
    return a[0], simulate(a[1], **a[2])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs", type=int, default=20)
    runs = p.parse_args().runs
    cases = [dict(pair=pair, total=total, lift=lift) for total in (2.6, 2.9) for lift in (None, 0.025) for pair in PAIRS]
    jobs = [(i, 7000 + s, c) for i, c in enumerate(cases) for s in range(runs)]
    print("시뮬레이션 결과이며 실물 시험이 아님. 시연: 전진, 후진, 좌우 회전, 전진+회전, 정지 버튼")
    print("총무게   발 들기 목표   서보 짝   안 넘어짐   앉은 뒤 정지   뜬 높이(중앙값)   최대 기울기   RMS/정격(최대)   잘린 각도")
    with multiprocessing.Pool() as pool:
        out = {}
        for i, r in pool.imap(job, jobs):
            out.setdefault(i, []).append(r)
            if len(out[i]) < runs:
                continue
            c, ok = cases[i], [x for x in out[i] if x["fell"] is None]
            done = [x for x in ok if x["states"][-1][1] == STOP and any(s[1] == SIT for s in x["states"])]
            line = f"{c['total']:.1f} kg   {(c['lift'] or unit1.Crawl.LIFT) * 1000:.0f} mm   {c['pair']:4s}   {len(ok)}/{runs}   {len(done)}/{runs}"
            if ok:
                line += (f"   {np.median([x['lift'] for x in ok]):.1f} mm   {max(x['tilt'] for x in ok):.1f}도   "
                         f"{max(x['rms'] for x in ok):.0f} %   {max(x['cut'] for x in ok):.2f}도")
            print(line, flush=True)


if __name__ == "__main__":
    main()
