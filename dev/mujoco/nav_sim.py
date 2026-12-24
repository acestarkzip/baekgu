#!/usr/bin/env python3
"""BAEKGU in a room, with the sensors navigation needs: a 2D lidar, an IMU and odometry from its own legs. No ROS in here.

    pip install numpy mujoco
    python3 nav_sim.py                 # walks a fixed route and prints how far the leg odometry is off
    python3 test_nav_sim.py

ros2_bridge.py puts this on ROS 2 topics. The robot sees only what the real one could measure; the true position is kept
for judging (NavSim.truth) and never enters the odometry.

    gait      "crawl" = dev/hardware/deploy/crawl_gait.py (0.1 m/s, no policy file needed), or an exported policy folder
    commands  go through supervisor.py, the safety code of the robot: speed limits, tilt stop, STOP = sit down
    lidar     360 beams, 10 Hz, 12 m, 1 cm noise. No lidar has been chosen yet: these are typical values, its weight is NOT in
              the model. The beams of one turn are measured one after the other, so walking bends the scan as on a real one
    odometry  joint encoders (12 bit, with the calibration error of +-0.03 rad), roll, pitch and gyro (noise and a bias)
"""
import math
import sys

import numpy as np

import policy_walk as pw
from crawl_gait import HIP, JOINTS, LEGS, TX, VX_MAX, WZ_MAX, YO, CrawlController, crawl_limits
from supervisor import STOP, Supervisor

DT = 0.02
SEEN = 4                                           # geom group of everything the lidar can hit
LIDAR = (0.0, 0.0, 0.07)                           # above the shell, in the frame of base_link (m)
BEAMS, TURNS, RANGE, RANGE_NOISE = 360, 10, (0.05, 12.0), 0.01
FOOT, FOOT_R = 0.121, 0.013                        # knee to the middle of the foot, radius of the foot (m), as in baekgu.xml
FOOT_Y = 0.006
GYRO_BIAS, GYRO_NOISE, TILT_NOISE = 0.002, 0.002, 0.005       # rad/s, rad/s, rad: assumed, no IMU has been chosen yet

# x, y, half size x, half size y (m); everything is 0.5 m high. Two rooms, 4 x 3 m, with a 1.2 m opening. Start = 0, 0
ROOM = ((1.2, -1.25, 2.05, 0.05), (1.2, 1.85, 2.05, 0.05), (-0.85, 0.3, 0.05, 1.5), (3.25, 0.3, 0.05, 1.5),
        (1.4, -0.3, 0.05, 0.9), (0.6, -0.75, 0.15, 0.15), (2.45, 0.75, 0.15, 0.2), (0.1, 1.5, 0.3, 0.12))


def world(boxes=ROOM):
    import mujoco
    s = mujoco.MjSpec.from_file(str(pw.HERE / "baekgu.xml"))
    s.geom("floor").group = SEEN
    for k, (x, y, a, b) in enumerate(boxes):
        s.worldbody.add_geom(name=f"wall{k}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, 0.25], size=[a, b, 0.25],
                             group=SEEN, rgba=[.75, .62, .45, 1])
    s.body("base_link").add_geom(name="lidar", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[LIDAR[0], LIDAR[1], LIDAR[2] - 0.02],
                                 size=[0.02, 0.018, 0], group=2, contype=0, conaffinity=0, rgba=[.1, .1, .1, 1])
    return s.compile()


class Gait:
    """The crawl or a policy behind one interface; `sit` (12 angles, JOINTS order) replaces both while the robot sits down."""

    def __init__(self, name):
        self.crawl = CrawlController(DT) if name == "crawl" else None
        self.inner = None if self.crawl else pw.load_policy(name)
        self.obs_names, self.act_names = (list(JOINTS),) * 2 if self.crawl else (self.inner.obs_names, self.inner.act_names)
        self.sit = None

    def reset(self):
        self.sit = None
        self.crawl.start_from(pw.STAND) if self.crawl else self.inner.reset()

    def moving(self, cmd):
        return any(cmd) if self.crawl else self.inner.moving(cmd)

    def step(self, gyro, gravity, cmd, q, qd, t):
        if self.sit is not None:
            return np.array([self.sit[JOINTS.index(j)] for j in self.act_names]), None
        if self.crawl:
            return np.array(self.crawl.step(cmd)), None
        return self.inner.step(gyro, gravity, cmd, q, qd, t)


def rotation(roll, pitch, yaw):
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a), math.sin(a)) for a in (roll, pitch, yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


class LegOdometry:
    """Where the robot thinks it is. A foot on the floor does not slide, so the body moves by what the foot moves backward,
    plus the roll of the round foot. Feet near the lowest one count as standing: there is no contact sensor.
    Heading comes from the gyro alone; slipping feet and gyro bias add up, which is what SLAM is there to correct."""

    NEAR = 0.004                                   # m above the lowest foot at which a foot no longer counts

    def __init__(self):
        self.x = self.y = self.yaw = self.height = 0.0
        self.bias, self.still = 0.0, 0.0           # gyro bias (rad/s), learned while standing; how long it has stood (s)
        self.v = np.zeros(3)                       # forward, left (m/s), turn (rad/s)
        self.last = None

    def feet(self, q, roll, pitch, yaw):
        """Middle of each foot relative to the body, in world directions, and the pitch of each shin."""
        out = []
        for k, leg in enumerate(LEGS):
            a, b, c = q[3 * k:3 * k + 3]
            side = 1 if leg[0] == "l" else -1
            p = np.array([TX[leg] - 0.13 * math.sin(b) - FOOT * math.sin(b + c), side * (YO + FOOT_Y),
                          -0.13 * math.cos(b) - FOOT * math.cos(b + c)])
            out.append(rotation(a, 0, 0) @ p + (*HIP[leg], 0))
        return np.array(out) @ rotation(roll, pitch, yaw).T, pitch + q[1::3] + q[2::3]

    def update(self, q, roll, pitch, gyro_z, standing=False, dt=DT):
        """standing: nothing is commanded and all feet are down, so whatever the gyro still says is its bias."""
        self.still = self.still + dt if standing else 0.0
        if self.still > 0.5:
            self.bias += (gyro_z - self.bias) * dt / min(self.still - 0.5 + dt, 5.0)
        turn = (gyro_z - self.bias) * dt
        yaw = self.yaw + turn
        feet, shin = self.feet(np.asarray(q), roll, pitch, yaw)
        if self.last is not None:
            before, shin_before = self.last
            up = np.minimum(feet[:, 2] - feet[:, 2].min(), 1) + np.minimum(before[:, 2] - before[:, 2].min(), 1)
            w = np.clip(1 - up / 2 / self.NEAR, 0, 1)
            mid = self.yaw + turn / 2
            ahead = np.array([math.cos(mid), math.sin(mid)])
            move = FOOT_R * (shin - shin_before)[:, None] * ahead - (feet - before)[:, :2]
            dx, dy = (w[:, None] * move).sum(0) / w.sum()
            self.x, self.y = self.x + dx, self.y + dy
            now = np.array([dx * ahead[0] + dy * ahead[1], dy * ahead[0] - dx * ahead[1], turn]) / dt
            self.v += (now - self.v) * 0.1         # smoothed over about 0.2 s: single steps are only noise
        self.yaw, self.last, self.height = yaw, (feet, shin), FOOT_R - feet[:, 2].min()


class NavSim:
    def __init__(self, gait="crawl", servo="servo", seed=0, boxes=ROOM, limits=None, **robot):
        import mujoco
        self.mj, self.gait = mujoco, Gait(gait)
        self.robot = pw.Robot(self.gait, servo, seed, model=world(boxes), **robot)
        self.limits = limits or (crawl_limits() if self.gait.crawl else None)
        self.sup = Supervisor([], self.limits, joint_names=JOINTS)
        self.rng = np.random.default_rng(seed + 1)
        self.bias = self.rng.choice((-1, 1)) * GYRO_BIAS
        self.t, self.k, self.falls, self.stop = 0.0, 0, 0, False
        self.state, self.why, self.used = "STAND", None, [0.0, 0.0, 0.0]
        self.ranges = np.full(BEAMS, np.inf)
        self.group = np.zeros(6, np.uint8)
        self.group[SEEN] = 1
        self.odom = LegOdometry()
        self.sense()
        self.odom.height = self.robot.d.qpos[2]

    def sense(self):
        """Joint angles, roll, pitch, gyro and acceleration as the robot would read them."""
        r, n = self.robot, self.rng.normal
        *_, roll, pitch = r.pose()
        step = 2 * math.pi / 4096
        self.q = np.round((r.d.qpos[7:] - r.zero) / step) * step
        self.roll, self.pitch = roll + n(0, TILT_NOISE), pitch + n(0, TILT_NOISE)
        self.gyro = r.d.sensor("gyro").data + n(0, GYRO_NOISE, 3) + (0, 0, self.bias)
        self.acc = r.d.sensor("accelerometer").data + n(0, 0.05, 3)
        turn = (self.gyro[1] * math.sin(self.roll) + self.gyro[2] * math.cos(self.roll)) / math.cos(self.pitch)
        self.odom.update(self.q, self.roll, self.pitch, turn, self.standing)

    @property
    def standing(self):
        c = self.gait.crawl
        return not any(self.used) and self.gait.sit is None and (c.feet_down and c._from is None if c else self.robot.still >= 1)

    def step(self, cmd):
        """20 ms with this velocity command (vx, vy, wz). Returns the finished lidar turn (BEAMS,) or None."""
        r = self.robot
        *_, roll, pitch = r.pose()
        self.state, use, self.why = self.sup.step(
            now=self.t, sensor_time=self.t, roll=self.roll, pitch=self.pitch, telemetry={}, q=self.q.tolist(), target=r.target.tolist(),
            phone_cmd=cmd, phone_time=self.t, phone_stop=self.stop)
        if self.sup.sit_target is not None:
            self.gait.sit = list(self.sup.sit_target)
        self.used = use if self.state != STOP else [0.0, 0.0, 0.0]
        r.hold = self.gait.crawl is None and self.gait.sit is None
        place = r.pose()[:3]
        if r.step(self.used) is None:              # fell: stand up again on the spot (simulation only)
            self.falls += 1
            self.put(*place)
        self.t += DT
        self.sense()
        return self.scan()

    def resume(self):
        """What a person does after a STOP: clear it. The robot stands up again."""
        self.stop = False
        self.sup.reset()
        self.put(*self.robot.pose()[:3], fresh=True)

    def put(self, x, y, yaw, fresh=False):
        d = self.robot.d
        if fresh:
            self.robot.reset()
        d.qpos[:2] = x, y
        d.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
        self.mj.mj_forward(self.robot.m, d)
        self.odom.last = None

    def scan(self):
        """Each 20 ms measures the next part of the turn, so one turn spans 100 ms."""
        parts = round(1 / TURNS / DT)
        part = self.k % parts
        mine = np.arange(BEAMS * part // parts, BEAMS * (part + 1) // parts)
        a = -math.pi + 2 * math.pi * mine / BEAMS
        d = self.robot.d
        R = d.xmat[1].reshape(3, 3)
        rays = np.c_[np.cos(a), np.sin(a), np.zeros(len(a))] @ R.T
        hit, dist = np.empty(len(a), np.int32), np.empty(len(a))
        self.mj.mj_multiRay(self.robot.m, d, d.xpos[1] + R @ np.array(LIDAR), rays.ravel(), self.group, 1, -1, hit, dist, None, len(a),
                            RANGE[1])
        dist = np.where(hit >= 0, dist + self.rng.normal(0, RANGE_NOISE, len(a)), np.inf)
        self.ranges[mine] = np.where((dist < RANGE[0]) | (dist > RANGE[1]), np.inf, dist)
        self.k += 1
        return self.ranges.copy() if part == parts - 1 else None

    @property
    def truth(self):
        """x, y, yaw in the frame the odometry started in. For judging only."""
        return self.robot.pose()[:3]


def angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    gait = sys.argv[1] if len(sys.argv) > 1 else "crawl"
    v, w = (VX_MAX, WZ_MAX) if gait == "crawl" else (0.25, 0.6)
    print(f"gait {gait}, open floor: leg odometry against the true position\nseed  route              walked   position off      heading off  falls")
    for name, plan in (("straight, 40 s", ((40, (v, 0, 0)),)), ("turn, 20 s", ((20, (0, 0, w)),)),
                       ("square, 100 s", ((20, (v, 0, 0)), (5, (0, 0, w))) * 4)):
        for seed in range(3):
            s, path, last = NavSim(gait, seed=seed, boxes=()), 0.0, None
            for seconds, cmd in ((3, (0, 0, 0)), *plan, (3, (0, 0, 0))):
                for _ in range(round(seconds / DT)):
                    s.step(cmd)
                    if s.k % 50 == 0:
                        path += math.dist(last, s.truth[:2]) if last else 0
                        last = s.truth[:2]
            x, y, yaw = s.truth
            off = math.hypot(s.odom.x - x, s.odom.y - y)
            print(f"{seed:4d}  {name:16s}  {path:6.2f} m  {off * 100:6.1f} cm ({off / max(path, .01) * 100:4.1f} %)  "
                  f"{math.degrees(angle(s.odom.yaw - yaw)):+6.1f} deg  {s.falls}", flush=True)


if __name__ == "__main__":
    main()
