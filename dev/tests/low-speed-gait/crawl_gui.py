#!/usr/bin/env python3
"""BAEKGU in a simulation window, driven from the phone page, with the body screen. No servo, no Isaac Lab, no GPU needed.

The code the robot will use (phone page, supervisor.py, body_state.py, crawl_gait.py, encoder counts) drives the MuJoCo
model of crawl_runtime_check.py in real time. Temperatures are MADE UP: heat one knee with a key to see what happens.

    pip install numpy mujoco
    python3 crawl_gui.py          # macOS: mjpython crawl_gui.py
Open the printed address in a browser, on this computer or on a phone in the same Wi-Fi. The third address (&watch=1)
shows the servos of the same simulated robot in a second window; it sends no command. A wide window shows both at once.

Keys in the simulation window (click it first):
    H   heat the right rear knee 1 C per second, press again to let it cool
    J   jam the right rear thigh (it cannot move any more)
    R   start again after a stop: stands up, frees the jam; refused while a servo is still too hot
"""
import argparse
import math
import queue
import re
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(ROOT / "dev/hardware/deploy"), str(ROOT / "dev/hardware/deploy/phone")]
import crawl_runtime_check as crc  # noqa: E402
import low_speed_gait_check as base  # noqa: E402
from body_state import REST, BodyState  # noqa: E402
from crawl_gait import JOINTS, LEGS, CrawlController, crawl_limits  # noqa: E402
from phone_server import CommandSource, lan_ip, serve  # noqa: E402
from self_check import SelfCheck  # noqa: E402
from servo_map import AXES, STANCE, clamp_targets  # noqa: E402
from stop_replay import StopReplay  # noqa: E402
from supervisor import RUN, STAND, STOP, Supervisor  # noqa: E402

HOT, JAM = JOINTS.index("rb_shin"), JOINTS.index("rb_thigh")
ROOM_C = 35.0
# Same as "stops" and FRICTION in dev/hardware/deploy/sit_sim_check.py. The stops are the provisional angles of PR 31 (rad):
# they are NOT designed or built yet. Friction of an unpowered servo: published STS3215 12 V fit (Rhoban BAM), not measured here.
STOPS = {1: (-0.07, 0.72), 2: (-1.22, -0.28)}           # joint number in the leg: thigh, knee
FRICTION = 0.2                                          # N.m

# Broken servos for the check before walking (self_check.py)
SLOW_ONE, SWAPPED = JOINTS.index("lf_thigh"), (JOINTS.index("rf_thigh"), JOINTS.index("rb_thigh"))
FAULTS = {None: "고장 없음", "slow": "왼쪽 앞 허벅지 서보의 가속 설정이 빠짐", "wrong": "오른쪽 앞뒤 허벅지 서보의 연결이 서로 바뀜"}
SOFT = 0.4                                              # part of the stall torque; the crawl stays upright (servo_features_check.py)
WALL_GAP = 0.30                                         # m from the middle of the body
WALL = '<body name="wall" mocap="true" pos="0 0 -5"><geom name="wall" type="box" size=".02 .3 .15" rgba=".9 .6 .3 1" contype="3"/></body></worldbody>'
# The body box of the simplified model ends 4 cm behind the nose. This box has the size of the drawn shell and touches only the wall.
BUMPER = '<geom name="bumper" type="box" size=".186 .057 .037" pos="-.004 0 -.01" rgba="0 0 0 0" contype="0" conaffinity="2"/>'


def quat(r, p, y):
    """URDF roll, pitch, yaw -> MuJoCo quaternion."""
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(v / 2), math.sin(v / 2)) for v in (r, p, y))
    return f"{cr * cp * cy + sr * sp * sy} {sr * cp * cy - cr * sp * sy} {cr * sp * cy + sr * cp * sy} {cr * cp * sy - sr * sp * cy}"


def looks(xml):
    """Put the BAEKGU meshes on the simplified model. They are only drawn: contacts, masses and joints do not change.
    Returns (xml, files). MuJoCo reads only the last group of an OBJ file, so the group lines are left out."""
    import xml.etree.ElementTree as ET
    folder, shown, meshes = ROOT / "simulation", {}, set()
    for link in ET.parse(folder / "baekgu.urdf").getroot().iter("link"):
        v = link.find("visual")
        if v is not None:
            name, o = Path(v.find("geometry/mesh").get("filename")).stem, v.find("origin")
            meshes.add(name)
            color = {"frame": ".25 .25 .25 1", "femur": ".3 .3 .3 1"}.get(name, ".95 .95 .95 1")
            shown[link.get("name")] = (f'<geom type="mesh" mesh="{name}" pos="{o.get("xyz")}" quat="{quat(*map(float, o.get("rpy").split()))}" '
                                       f'rgba="{color}" contype="0" conaffinity="0"/>')
    assets = "".join(f'<mesh name="{n}" file="{n}.obj" inertia="shell"/>' for n in sorted(meshes))
    xml = xml.replace("<worldbody>", f'''<visual><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5"/></visual><asset>{assets}
        <texture name="sky" type="skybox" builtin="gradient" rgb1=".75 .82 .9" rgb2=".35 .42 .5" width="64" height="384"/>
        <texture name="grid" type="2d" builtin="checker" rgb1=".55 .6 .62" rgb2=".48 .53 .55" width="256" height="256"/>
        <material name="grid" texture="grid" texrepeat="100 100"/></asset><worldbody><light pos="0 0 3" dir="0 0 -1" directional="true"/>''')
    xml = xml.replace('type="plane"', 'type="plane" material="grid"')
    xml = xml.replace('<geom type="box"', shown["base_link"] + shown["frame"] + BUMPER + '<geom rgba="0 0 0 0" type="box"')
    for leg in LEGS:
        for k, part in enumerate(("shoulder", "thigh", "shin")):
            xml = re.sub(rf'(<joint name="{leg}{k}"[^>]*/>)', lambda m: m.group(1) + shown[f"{leg}_{part}"], xml)
    files = {}
    for n in meshes:
        lines = (folder / "meshes" / f"{n}.obj").read_text(encoding="utf-8").splitlines(keepends=True)
        files[f"{n}.obj"] = "".join(x for x in lines if not x.startswith(("g ", "o ", "mtllib", "usemtl"))).encode()
    return xml, files


class Sim:
    def __init__(self, src, stops=True, mu=0.8):
        import mujoco
        self.mj, self.src = mujoco, src
        plain = mujoco.MjModel.from_xml_string
        mujoco.MjModel.from_xml_string = lambda xml: plain(*looks(xml.replace("</worldbody>", WALL)))    # crc.model builds the same model, with looks
        try:
            self.m = crc.model(crc.INERTIA, mu)
        finally:
            mujoco.MjModel.from_xml_string = plain
        self.d = mujoco.MjData(self.m)
        self.damping = self.m.dof_damping.copy()
        if stops:
            for leg in LEGS:
                for k, limits in STOPS.items():
                    self.m.jnt_range[self.m.joint(f"{leg}{k}").id] = limits
        self.sup, self.body, self.gait = Supervisor(range(1, 13), crawl_limits(), joint_names=JOINTS), BodyState(JOINTS), CrawlController()
        self.temp, self.heating, self.t, self.said = ROOM_C, False, 0.0, None
        self.check, self.replay, self.cap, self.wall = SelfCheck(), StopReplay(JOINTS), None, self.m.body("wall").mocapid[0]
        self.zero, self.noise = np.zeros(12), None                            # only used by servo_features_check.py
        self.break_servo(None)
        self.stand()

    def stand(self):
        q0 = np.array([STANCE[a] for a in AXES] * 4)
        self.mj.mj_resetData(self.m, self.d)
        self.m.dof_damping[:] = self.damping
        self.rest_friction(0.0)
        self.d.qpos[7:], self.d.qpos[2] = q0, 0.256
        self.mj.mj_forward(self.m, self.d)
        self.gait.start_from(q0)
        self.sp, self.spv = crc.servo_angles(q0), np.zeros(12)
        self.queue = [self.sp.copy()] * (round(crc.DELAY * 1000) + 1)
        self.goal, self.target, self.tau, self.on = self.sp.copy(), q0.tolist(), np.zeros(12), True

    def start_check(self):
        """Only while standing on four feet and not stopped. Afterwards the gait starts from the last target again."""
        if self.on and self.gait.feet_down and not self.check.active and self.sup.sitting is None:
            self.check.start(self.target)
            self.gait.start_from(self.target)
            return True
        return False

    def set_soft(self, on):
        """Soft legs: torque limit register 48 of all 12 servos."""
        self.cap = SOFT if on else None
        self.body.soft(SOFT * 100 if on else 100)

    def put_wall(self, on):
        """A wall across the path, WALL_GAP ahead of the robot; it does not move."""
        w, x, y, z = self.d.qpos[3:7]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.d.mocap_pos[self.wall] = ([self.d.qpos[0] + math.cos(yaw) * WALL_GAP, self.d.qpos[1] + math.sin(yaw) * WALL_GAP, 0.15]
                                       if on else [0, 0, -5])
        self.d.mocap_quat[self.wall] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]

    def wall_force(self):
        """N that the robot pushes the wall with, along the wall's normal."""
        total, f, g = 0.0, np.zeros(6), self.m.geom("wall").id
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if g in (c.geom1, c.geom2):
                self.mj.mj_contactForce(self.m, self.d, i, f)
                total += f[0]
        return total

    def break_servo(self, fault):
        """fault: None or a key of FAULTS. The program is not told: self_check.py has to find it."""
        self.fault = fault
        self.acc, self.wire = np.full(12, crc.ACCEL), np.arange(12)
        if fault == "slow":
            self.acc[SLOW_ONE] = 8.5                                          # measured with register 41 not in effect
        elif fault == "wrong":
            self.wire[list(SWAPPED)] = SWAPPED[::-1]

    def read(self):
        """What the 12 servos answer, by ID: joint angles (rad, through the encoder counts) and loads (%)."""
        if self.noise is None and self.fault is None:
            return self.d.qpos[7:].tolist(), (self.tau / base.STALL * 100).tolist()
        u = (crc.servo_angles(self.d.qpos[7:]) - self.zero)[self.wire]
        load = (self.tau / base.STALL * 100)[self.wire]
        if self.noise is not None:
            load = np.round(load + self.noise.normal(0, 2, 12))
        counts = np.rint((u - crc.REF) * crc.K) + 2048
        q = crc.MAP.to_joints(dict(zip(JOINTS, counts)))
        return [q[j] for j in JOINTS], load.tolist()

    def rest_friction(self, value):
        """Gear friction of the servos, only used with torque OFF: it keeps the shoulders from sliding apart."""
        for leg in LEGS:
            for k in (0, 1):
                self.m.dof_frictionloss[self.m.joint(f"{leg}{k}").dofadr[0]] = value
        self.m.tendon_frictionloss[:] = value                                 # the knee servo acts through the linkage

    def key(self, k):
        if k == "H":
            self.heating = not self.heating
            print(f"[H] 오른쪽 뒤 무릎 {'가열 시작' if self.heating else '가열 끝, 식는 중'} ({self.temp:.0f}°C)", flush=True)
        elif k == "J" and self.on:
            self.m.dof_damping[6 + JAM] = 200.0
            print("[J] 오른쪽 뒤 허벅지를 굳혔어요. 조이스틱을 밀어 걸어 보세요.", flush=True)
        elif k == "R":
            self.body.clear_jam()
            if self.body.care.level == REST and self.body.jammed is None and self.body.hot:
                print(f"[R] 아직 뜨거워요 ({self.temp:.0f}°C). {self.body.L.resume_temp_c:.0f}°C보다 낮아지면 다시 눌러 주세요.", flush=True)
                return
            self.stand()
            self.sup.reset()
            self.replay.reset()
            self.check = SelfCheck()
            self.src.clear_stop()
            print("[R] 다시 시작", flush=True)
        elif k == "6":
            print("[6] 점검 시작" if self.start_check() else "[6] 제자리에 서 있을 때만 점검할 수 있어요", flush=True)
        elif k == "7":
            faults = list(FAULTS)
            self.break_servo(faults[(faults.index(self.fault) + 1) % len(faults)])
            print(f"[7] {FAULTS[self.fault]}. 6번으로 점검해 보세요.", flush=True)
        elif k == "8":
            self.set_soft(self.cap is None)
            print(f"[8] 부드러운 다리 {'끔' if self.cap is None else f'켬: 서보 힘을 {self.cap * 100:.0f} %까지만'}", flush=True)
        elif k == "9":
            on = self.d.mocap_pos[self.wall][2] < 0
            self.put_wall(on)
            print(f"[9] 벽 {'세움: 앞으로 걸어 보세요' if on else '치움'}", flush=True)

    def tick(self):
        """20 ms: one round of the robot's control loop, then 20 physics steps."""
        d = self.d
        for what in self.src.take():
            self.start_check() if what == "check" else self.set_soft(what == "soft")
        self.temp = min(60.0, self.temp + 0.02) if self.heating else max(ROOM_C, self.temp - 0.04)
        temps = {HOT + 1: round(self.temp)}
        q, load = self.read()
        telemetry = {i: dict(temp=temps.get(i, ROOM_C), volt=12.0, load_pct=load[i - 1]) for i in range(1, 13)}
        w, x, y, z = d.qpos[3:7]
        roll, pitch = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(np.clip(2 * (w * y - z * x), -1, 1))
        if self.noise is not None:
            roll, pitch = roll + self.noise.normal(0, 0.003), pitch + self.noise.normal(0, 0.003)
        live = dict(q=q, target=self.target) if self.on else {}
        care = self.body.update(telemetry, self.t, **live)
        cmd, t_cmd, stop = self.src.latest()
        if self.check.active or self.check.problems:
            cmd = (0.0, 0.0, 0.0)                                             # no walking during or after a failed check
        state, use, why = self.sup.step(now=self.t, sensor_time=self.t, roll=roll, pitch=pitch, telemetry=telemetry, q=q,
                                        target=self.target, phone_cmd=cmd, phone_time=t_cmd, phone_stop=stop, phone_cut=self.src.cut,
                                        slow=care.slow, rest=care.rest)
        if state not in (RUN, STAND):
            self.check.abort(why)
        self.src.set_state(state, why, use)
        self.src.set_body(dict(self.body.snapshot(), sim=True))
        self.src.set_tools(dict(check=self.check.snapshot(), soft=self.cap is not None, side=False))
        self.replay.add(self.t, state, why, q, self.target, telemetry, self.body.jammed or (self.body.hot and self.body.snapshot()["hottest"]) or None)
        if self.replay.fresh:
            self.src.set_replay(dict(self.replay.take(), sim=True, slow_temp=self.body.L.slow_temp_c, rest_temp=self.body.L.rest_temp_c))
        if (state, why) != self.said:
            self.said = (state, why)
            print(f"{self.t:6.1f}s  {state:5s} {why or ''}", flush=True)
        if state == STOP:
            if self.on:
                self.rest_friction(FRICTION)
            self.on = False
        else:
            checking = self.check.step(self.t, q, roll, pitch)
            if checking:
                self.gait.start_from(checking)
            want = self.sup.sit_target or checking or self.gait.step(use)
            safe, _ = clamp_targets(dict(zip(JOINTS, want)))
            self.target = [safe[j] for j in JOINTS]
            counts = crc.MAP.to_counts(safe)
            by_id = crc.REF + (np.array([counts[j] for j in JOINTS]) - 2048) / crc.K
            self.goal = by_id[self.wire] + self.zero
        for _ in range(20):
            self.queue.append(self.goal)
            self.sp, self.spv = base.profile(self.sp, self.spv, self.queue.pop(0), self.acc, 0.001)
            self.tau = crc.drive(self.m, d, self.sp, cap=self.cap, on=self.on)
            self.mj.mj_step(self.m, d)
        self.t += 0.02
        return state


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--no-stops", action="store_true", help="legs without mechanical stops: the robot collapses after torque OFF")
    a = p.parse_args()
    import mujoco.viewer
    clock = [0.0]                                       # the phone packets are timed on the simulation clock
    src = CommandSource(clock=lambda: clock[0])
    sim, keys = Sim(src, stops=not a.no_stops), queue.Queue()
    httpd, token = serve(src, a.port)
    try:
        with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=lambda k: keys.put(chr(k)) if k < 128 else None,
                                          show_left_ui=False, show_right_ui=False) as view:
            print(f"\n이 컴퓨터에서 열기: http://127.0.0.1:{a.port}/?k={token}\n휴대폰에서 열기 (같은 Wi-Fi): http://{lan_ip()}:{a.port}/?k={token}"
                  f"\n몸 상태만 보기 (두 번째 창): http://127.0.0.1:{a.port}/?k={token}&watch=1"
                  "\n\n시뮬레이션 창을 클릭하고: H 무릎 가열/식히기, J 허벅지 굳히기, R 다시 시작. 온도는 가짜 값이에요."
                  "\n6 출발 전 점검, 7 서보 고장 바꾸기, 8 부드러운 다리 켜기/끄기, 9 앞에 벽 세우기/치우기. 멈춘 뒤에는 조종 화면에서 '멈춘 이유 보기'.\n"
                  + ("다리 스토퍼 없음: 토크 OFF 뒤 주저앉아요.\n" if a.no_stops else
                     "다리 스토퍼가 있다고 가정해요 (실물에는 아직 없음). 없을 때를 보려면 --no-stops\n"), flush=True)
            with view.lock():
                view.cam.type, view.cam.trackbodyid = mujoco.mjtCamera.mjCAMERA_TRACKING, 1
                view.cam.distance, view.cam.azimuth, view.cam.elevation = 0.95, 140, -18
            due = time.monotonic()
            while view.is_running():
                while not keys.empty():
                    sim.key(keys.get())
                with view.lock():
                    sim.tick()
                    # the viewer also uses J (joint arrows) and H (convex hulls) as its own switches: keep both off
                    view.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = view.opt.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] = 0
                clock[0] = sim.t
                view.sync()
                due = max(due + 0.02, time.monotonic() - 0.1)           # a slow computer runs late, it does not jump
                time.sleep(max(0.0, due - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()


if __name__ == "__main__":
    main()
