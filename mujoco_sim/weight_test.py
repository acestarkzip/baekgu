#!/usr/bin/env python3
"""무게 시험: 백구 1호기(Yertle 원본 비율 + C018)가 몇 kg까지 네박자 걸음을 견디는지 MuJoCo로 본다. CPU만 쓰고 실물은 건드리지 않는다.

    pip install numpy mujoco
    python3 weight_test.py                                 # 2.54 kg부터 여러 무게 (기본 시드 10개)
    python3 weight_test.py --total 2.6 3.0 --seeds 30      # 원하는 총무게 (kg)
    python3 weight_test.py --total 2.6 --view              # 한 번 걷는 모습을 창으로 본다 (맥은 mjpython)
    python3 weight_test.py --total 2.6 --save robot.xml    # MuJoCo 모델 파일로 저장

무게, 무게중심, 관성, 관절 위치는 simulation/yertle_c018/baekgu_yertle_c018.urdf에서 읽는다. 총무게에서 모자라는 만큼(전선, 짐)은
몸통 가운데에 더하고, --load-x와 --load-z(m)로 그 위치를 옮긴다. 걸음은 robot/deploy/crawl_gait.py의 식에 새 다리 길이를 넣은 것이다.

서보 쪽에서 계산하는 것: 무릎 링크(Yertle 원본 비율), 가속 제한, 지연, PD, 토크-속도 곡선, 힘 제한(기본 40 %).
빠진 것: 기어 마찰, 링크 유격, 부품 휨, 발열, 울퉁불퉁한 바닥. 서보 이득 kp 25와 회전자 관성 0.018은 추정이다.
"""
import argparse
import csv
import math
import multiprocessing
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
URDF = HERE.parent / "simulation/yertle_c018/baekgu_yertle_c018.urdf"
sys.path[:0] = [str(HERE), str(HERE.parent / "robot/deploy")]
import crawl_gait as gait  # noqa: E402
from low_speed_gait_check import KD, KP, RATED, STALL, VMAX, profile  # noqa: E402

LEGS, PARTS = gait.LEGS, ("shoulder", "thigh", "shin")
JOINTS = [f"{leg}_{p}" for leg in LEGS for p in PARTS]
T, N = np.arange(1, 12, 3), np.arange(2, 12, 3)
L1, L2, FOOT = 0.130, 0.12405, 0.011                        # 허벅지, 무릎에서 발 중심까지, 발 반지름 (m)
CRANK = (math.radians(-12), math.radians(34))               # 무릎 서보 범위 (CAD 기준 각도)
COUPLE = math.radians(45)                                   # 무릎 서보 - 허벅지 서보의 상한 (멈춤턱은 49도)
ACCEL, DELAY, INERTIA = 47.0, 0.042, 0.018                  # crawl_runtime_check.py와 같은 값


# ------------------------------------------------------------------ 무릎 링크 (Yertle 원본 비율)
def knee_servo(thigh, knee):
    """관절 각도 -> 무릎 서보 각도 (CAD 기준 rad). 로커 27, 정강이 핀 24.013, 긴 링크 131 mm."""
    w, u = thigh - math.pi / 2, thigh + knee + math.pi / 2 + math.radians(8.734)
    y, z = 130 * np.cos(w) + 24.013 * np.cos(u), 130 * np.sin(w) + 24.013 * np.sin(u)
    r = np.hypot(y, z)
    return np.arctan2(z, y) + np.arccos(np.clip((27 ** 2 + r * r - 131 ** 2) / (54 * r), -1, 1)) - math.pi / 4


def slopes(thigh, knee, e=1e-5):
    return ((knee_servo(thigh + e, knee) - knee_servo(thigh - e, knee)) / (2 * e),
            (knee_servo(thigh, knee + e) - knee_servo(thigh, knee - e)) / (2 * e))


def cut(q, limits):
    """관절 목표를 설계 범위 안으로 자른다. (자른 목표, 가장 많이 자른 양 rad)"""
    out = np.clip(q, limits[:, 0], limits[:, 1])
    for t, n in zip(T, N):
        lo, hi = CRANK[0], min(CRANK[1], out[t] - math.pi / 4 + COUPLE)
        c = float(knee_servo(out[t], out[n]))
        for _ in range(20):
            if lo <= c <= hi:
                break
            out[n] += (np.clip(c, lo, hi) - c) / slopes(out[t], out[n])[1]
            c = float(knee_servo(out[t], out[n]))
    return out, float(np.abs(out - q).max())


# ------------------------------------------------------------------ 모델
def read_urdf(path=URDF):
    root = ET.parse(path).getroot()
    links, joints = {}, {}
    for k in root.iter("link"):
        i, o = k.find("inertial"), k.find("inertial/origin").get("xyz")
        g = i.find("inertia").attrib
        links[k.get("name")] = dict(mass=float(i.find("mass").get("value")), com=o,
                                    inertia=" ".join(g[a] for a in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")),
                                    meshes=[(v.find("geometry/mesh").get("filename"), v.find("material").get("name")) for v in k.iter("visual")],
                                    box=k.find("collision") if k.find("collision/geometry/box") is not None else None)
    for j in root.iter("joint"):
        m = j.find("limit")
        joints[j.get("name")] = dict(xyz=[float(x) for x in j.find("origin").get("xyz").split()], axis=j.find("axis").get("xyz"),
                                     range=(float(m.get("lower")), float(m.get("upper"))))
    return links, joints


def robot_mass(links):
    return sum(k["mass"] for k in links.values())


def setup_gait(joints):
    """crawl_gait.py의 식을 새 다리 치수로 쓴다. 이 프로그램 안에서만 바뀌고 로봇용 설정 파일은 그대로다."""
    gait.L1, gait.L2, gait.YO = L1, L2, abs(joints["lf_thigh"]["xyz"][1])
    for leg in LEGS:
        gait.HIP[leg], gait.TX[leg] = tuple(joints[f"{leg}_shoulder"]["xyz"][:2]), 0.0


def mjcf(total, load_x=0.0, load_z=0.0, mu=0.8, visual=False, height=0.25):
    links, joints = read_urdf()
    extra = total - robot_mass(links)
    if extra < -1e-3:
        raise SystemExit(f"총무게 {total} kg은 설계 무게 {robot_mass(links):.3f} kg보다 가볍습니다")

    def inside(name):
        k = links[name]
        s = f'<inertial pos="{k["com"]}" mass="{k["mass"]}" fullinertia="{k["inertia"]}"/>'
        if visual:
            s += "".join(f'<geom class="visual" mesh="{Path(f).stem}" material="{c}"/>' for f, c in k["meshes"])
        return s

    legs = ""
    for leg in LEGS:
        for p in PARTS:
            j = joints[f"{leg}_{p}"]
            legs += (f'<body name="{leg}_{p}" pos="{" ".join(map(str, j["xyz"]))}">{inside(f"{leg}_{p}")}'
                     f'<joint name="{leg}_{p}" axis="{j["axis"]}" range="{j["range"][0]} {j["range"][1]}"/>')
        legs += f'<geom name="{leg}_foot" class="foot" pos="0 0 {-L2}"/></body></body></body>'
    box = links["base_link"]["box"]
    size = " ".join(str(float(x) / 2) for x in box.find("geometry/box").get("size").split())
    cargo = (f'<body name="extra" pos="{load_x} 0 {load_z}"><geom type="box" size=".03 .02 .01" mass="{extra}" contype="0" conaffinity="0" '
             f'rgba=".9 .4 .2 1"/></body>') if extra > 1e-3 else ""
    assets = "".join(f'<mesh name="{Path(f).stem}" file="{(URDF.parent / f).resolve()}" inertia="shell"/>' for k in links.values() for f, _ in k["meshes"]) if visual else ""
    motors = "".join(f'<motor name="{j}" joint="{j}"/>' for j in JOINTS)
    rotor = "".join(f'<fixed name="{leg}_knee_servo" armature="{INERTIA}"><joint joint="{leg}_thigh" coef="1"/><joint joint="{leg}_shin" coef="1"/></fixed>' for leg in LEGS)
    return f'''<mujoco model="baekgu_yertle_c018"><compiler angle="radian" autolimits="true" inertiafromgeom="auto"/>
<option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="50" noslip_iterations="4"/>
<default><joint armature="{INERTIA}"/><geom friction="{mu} .005 .0001" solref=".005 1"/>
<default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/></default>
<default class="foot"><geom type="cylinder" size="{FOOT} .011" quat="1 1 0 0" rgba=".2 .2 .2 1"/></default></default>
<statistic center="0 0 .15" extent=".6"/><visual><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5"/><map znear=".05"/></visual>
<asset><material name="white" rgba=".95 .95 .95 1"/><material name="dark" rgba=".2 .2 .22 1"/>{assets}</asset>
<worldbody><light pos="0 0 2" dir="0 0 -1" type="directional"/><geom name="floor" type="plane" size="20 20 .1" rgba=".6 .65 .67 1"/>
<body name="base_link" pos="0 0 {height}"><freejoint name="base"/>{inside("base_link")}
<geom name="base" type="box" pos="{box.find("origin").get("xyz")}" size="{size}" group="3"/>{cargo}{legs}</body></worldbody>
<tendon>{rotor}</tendon><actuator>{motors}</actuator></mujoco>'''


def no_shin_rotor(m):
    """무릎 회전자는 관절이 아니라 무릎 서보 축(tendon)에 달려 있다."""
    m.dof_armature[6 + N] = 0.0


# ------------------------------------------------------------------ 한 번 걷기
def walk(total, seed, speed=0.033, seconds=14.0, cap=0.4, height=0.235, sway=0.012, duty=0.8, load_x=0.0, load_z=0.0, view=False):
    """1초 서 있다가 걷는다. 결과 dict: fell(넘어진 시각 또는 None), 거리, 서보 부하."""
    import mujoco
    _, joints = read_urdf()
    setup_gait(joints)
    limits = np.array([joints[j]["range"] for j in JOINTS])
    rng = np.random.default_rng(seed)
    m = mujoco.MjModel.from_xml_string(mjcf(total, load_x, load_z, rng.uniform(0.5, 0.9), visual=view))
    no_shin_rotor(m)
    d = mujoco.MjData(m)
    zero, acc = rng.uniform(-0.03, 0.03, 12), ACCEL * rng.uniform(0.92, 1.1, 12)     # 영점 오차, 서보별 가속
    worst_cut = 0.0

    def servo(q):
        u = np.array(q, float)
        u[N] = knee_servo(u[T], u[N])
        return u

    def pose(t):
        nonlocal worst_cut
        ramp = min(1.0, max(0.0, t / gait.PERIOD))
        q = gait.crawl_pose(max(0.0, t) / gait.PERIOD, speed * ramp, 0.0, ramp, height=height - FOOT, sway=sway, duty=duty)
        q, c = cut(np.array(q), limits)
        worst_cut = max(worst_cut, c)
        return q

    q0 = pose(0.0)
    d.qpos[2], d.qpos[7:] = height + 0.002, q0
    goal = servo(q0) + zero
    sp, spv, queue = goal.copy(), np.zeros(12), [goal] * (int(DELAY * 1000) + 1)
    sq, peak, full, count, tilt, x0, low = np.zeros(12), np.zeros(12), np.zeros(12), 0, 0.0, 0.0, 1.0
    window = None
    if view:
        import time

        import mujoco.viewer
        window, clock = mujoco.viewer.launch_passive(m, d), time.time()
    result = dict(total=total, seed=seed, fell=None)
    for k in range(int((seconds + 1) * 1000)):
        t = k * 0.001
        if k % 20 == 0:
            goal = servo(pose(t - 1.0)) + zero
        queue.append(goal)
        sp, spv = profile(sp, spv, queue.pop(0), acc, 0.001)
        q, qd = d.qpos[7:], d.qvel[6:]
        a, b = slopes(q[T], q[N])
        speed_s = qd.copy()
        speed_s[N] = a * qd[T] + b * qd[N]
        lim = np.minimum(STALL * np.maximum(1 - np.abs(speed_s) / VMAX, 0.15), cap * STALL)
        tau = np.clip(KP * (sp - servo(q)) - KD * speed_s, -lim, lim)
        d.ctrl[:] = tau
        d.ctrl[T], d.ctrl[N] = tau[T] + a * tau[N], b * tau[N]
        m.wrap_prm[0::2], m.wrap_prm[1::2] = a, b
        mujoco.mj_step(m, d)
        w, x, y, z = d.qpos[3:7]
        tilt = max(tilt, math.degrees(math.acos(np.clip(1 - 2 * (x * x + y * y), -1, 1))))
        if k == 1000:
            x0 = d.qpos[0]
        if k >= 500:
            sq += tau ** 2
            peak = np.maximum(peak, np.abs(tau))
            full += np.abs(tau) >= cap * STALL - 1e-6
            low = min(low, d.qpos[2])
            count += 1
        if window:
            if not window.is_running():
                break
            if k % 16 == 0:
                window.sync()
                time.sleep(max(0.0, clock + t - time.time()))
        if tilt > 35 or d.qpos[2] < 0.12:
            result["fell"] = round(t, 2)
            break
    rms = np.sqrt(sq / max(count, 1))
    i = int(rms.argmax())
    result.update(distance_m=d.qpos[0] - x0, tilt_deg=tilt, lowest_m=low, worst_joint=JOINTS[i], rms_pct=rms[i] / RATED * 100,
                  peak_nm=peak.max(), at_cap_pct=(full / max(count, 1)).max() * 100, cut_deg=math.degrees(worst_cut))
    return result


def job(a):
    return walk(*a[0], **a[1])


def main():
    links, _ = read_urdf()
    base = robot_mass(links)
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--total", type=float, nargs="+", default=[round(base, 2) + 0.005, 2.6, 2.8, 3.0, 3.25, 3.5, 4.0], help="총무게 kg")
    p.add_argument("--seeds", type=int, default=10)
    p.add_argument("--speed", type=float, default=0.033, help="m/s")
    p.add_argument("--seconds", type=float, default=14.0)
    p.add_argument("--cap", type=float, default=0.4, help="서보 힘 제한, 스톨의 몇 배")
    p.add_argument("--height", type=float, default=0.235, help="엉덩이 높이 m")
    p.add_argument("--load-x", type=float, default=0.0)
    p.add_argument("--load-z", type=float, default=0.0)
    p.add_argument("--csv")
    p.add_argument("--view", action="store_true")
    p.add_argument("--save")
    a = p.parse_args()
    opts = dict(speed=a.speed, seconds=a.seconds, cap=a.cap, height=a.height, load_x=a.load_x, load_z=a.load_z)
    print(f"설계 무게 {base:.3f} kg (전선 제외). 힘 제한 {a.cap * STALL:.2f} N·m, 정격 {RATED} N·m. 시뮬레이션 결과이며 실물 시험이 아님")
    if a.save:
        Path(a.save).write_text(mjcf(a.total[0], a.load_x, a.load_z, visual=True), encoding="utf-8")
        return print(f"{a.save}: {a.total[0]} kg")
    if a.view:
        return print(walk(a.total[0], 0, view=True, **opts))
    jobs = [((w, 9000 + s), opts) for w in a.total for s in range(a.seeds)]
    with multiprocessing.Pool() as pool:
        rows = pool.map(job, jobs, chunksize=1)
    print("총무게   안 넘어짐   간 거리   가장 낮은 엉덩이    RMS/정격(최대)   순간 최대    제한에 닿은 시간   가장 힘든 서보")
    for w in a.total:
        r = [x for x in rows if x["total"] == w]
        ok = [x for x in r if x["fell"] is None]
        h = max(r, key=lambda x: x["rms_pct"])
        print(f"{w:5.2f} kg   {len(ok):3d}/{len(r):<3d}   {np.mean([x['distance_m'] for x in ok]) * 100 if ok else float('nan'):5.1f} cm   {min(x['lowest_m'] for x in r) * 1000:8.0f} mm      "
              f"{h['rms_pct']:6.0f} %        {max(x['peak_nm'] for x in r):.2f} N·m    {max(x['at_cap_pct'] for x in r):6.1f} %         {h['worst_joint']}")
    print(f"각도를 설계 범위에 맞춰 자른 최대량 {max(x['cut_deg'] for x in rows):.1f}도")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows({k: (f"{v:.4g}" if isinstance(v, float) else v) for k, v in x.items()} for x in rows)


if __name__ == "__main__":
    main()
