"""BAEKGU 0.1 m/s four-beat crawl as a robot controller: standard library only, no policy, no hardware access.

One foot is in the air at a time and the body sways away from it. The motion and its settings are the reference crawl
of experiments/low-speed-gait (that check imports them from here, so there is one source). It is open loop: the IMU is
not an input, but the supervisor still needs it for the tilt stop.

    crawl = CrawlController()
    crawl.start_from(q)                       # measured joint angles, JOINTS order: moves to the crawl stance first
    every 20 ms:
        state, cmd, why = supervisor.step(...)            # Supervisor(ids, crawl_limits(), joint_names=JOINTS)
        target = supervisor.sit_target or crawl.step(cmd)                      # then clamp_targets -> to_counts -> write

What CrawlController adds to the reference: commands may change at any time. The stride follows the command over one
period; releasing the joystick fades stride, sway and lift out over one period and ends on four feet; forward and
backward use different leg orders, so a reversal first stops. Side steps do not exist (vy is ignored). Speed and turn
share one budget, |vx| / 0.1 + |wz| / 0.3 <= 1: more leaves the working range of the leg CAD (servo_map.WORK_RANGE).

The numbers in this file are the D2 leg. Unit 1 (original Yertle leg lengths) uses unit1.py, which passes its own `geo`.
Simulation only (crawl_runtime_check.py); never run on the robot.
"""
from __future__ import annotations

import math

L1, L2, YO = 0.130, 0.134, 0.027                        # thigh, shin (to the foot tip), shoulder-to-leg offset (m)
LEGS = ("lf", "rf", "lb", "rb")
JOINTS = tuple(f"{leg}_{j}" for leg in LEGS for j in ("shoulder", "thigh", "shin"))
HIP = {"lf": (0.090, 0.037), "rf": (0.090, -0.040), "lb": (-0.081, 0.038), "rb": (-0.081, -0.040)}
TX = {"lf": 0.025, "rf": 0.025, "lb": -0.043, "rb": -0.043}
FORWARD, BACK = ("lb", "lf", "rb", "rf"), ("lf", "lb", "rf", "rb")      # leg order; BACK for walking backward
PERIOD = 1.8                                            # s; settings chosen in PR 98
VX_MAX, WZ_MAX = 0.1, 0.3                               # m/s, rad/s


def ik(leg, x, y, z, geo=None):
    """geo: leg dimensions (L1, L2, YO, HIP, TX) of another robot; None = the ones of this file."""
    L1, L2, YO, TX = (geo.L1, geo.L2, geo.YO, geo.TX) if geo else _own()
    yo = YO if leg[0] == "l" else -YO
    x -= TX[leg]
    zp = -math.sqrt(max(y * y + z * z - yo * yo, 1e-9))
    roll = (math.atan2(z, y) - math.atan2(zp, yo) + math.pi) % (2 * math.pi) - math.pi
    c = (min(x * x + zp * zp, (L1 + L2 - 1e-4) ** 2) - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    knee = -math.acos(max(-1.0, min(1.0, c)))
    return [roll, math.atan2(-x, -zp) - math.atan2(L2 * math.sin(knee), L1 + L2 * math.cos(knee)), knee]


def _own():
    return L1, L2, YO, TX


def crawl_pose(phase, vx, wz, amount, order=FORWARD, period=PERIOD, height=0.24, duty=0.8, lift=0.015, sway=0.02,
               lead=0.0, xoff=0.0, geo=None):
    """12 joint targets (rad, JOINTS order) at `phase` (cycles). vx, wz set the stride, amount (0..1) scales
    lift and sway; vx = wz = amount = 0 is the crawl stance on four feet."""
    sw, out = 1 - duty, []
    hip, tx, yo = (geo.HIP, geo.TX, geo.YO) if geo else (HIP, TX, YO)
    body_y = -sway * amount * math.sin(2 * math.pi * (phase + lead))
    for leg in LEGS:
        s = (phase - order.index(leg) * 0.25 - (0.25 - sw) / 2) % 1
        hx, hy = hip[leg]
        fx, fy = hx + tx[leg] + xoff, hy + (yo if leg[0] == "l" else -yo)
        if s < sw:
            u = s / sw
            p, h = u - math.sin(2 * math.pi * u) / (2 * math.pi) - 0.5, lift * (1 - math.cos(2 * math.pi * u)) / 2
        else:
            p, h = 0.5 - (s - sw) / duty, 0.0
        stride = period * duty * p
        out += ik(leg, fx + (vx - wz * fy) * stride - hx, fy + wz * fx * stride - body_y - hy, -height + amount * h, geo)
    return out


def limit_command(cmd, vx_max=VX_MAX, wz_max=WZ_MAX):
    """(vx, vy, wz) from the supervisor -> (vx, wz) inside the shared budget; below 5 % of it: stand."""
    vx, wz = float(cmd[0]), float(cmd[2])
    use = abs(vx) / vx_max + abs(wz) / wz_max
    if not math.isfinite(use) or use < 0.05:
        return 0.0, 0.0
    k = 1 / max(1.0, use)
    return vx * k, wz * k


def crawl_limits(vx_max=VX_MAX, wz_max=WZ_MAX, **more):
    """SupervisorLimits for this gait (the default ones are the trot policy's)."""
    from supervisor import SupervisorLimits
    return SupervisorLimits(vx=(-vx_max, vx_max), vy=(0.0, 0.0), wz=(-wz_max, wz_max), **more)


class CrawlController:
    START_S = 2.0                                       # s from the measured pose to the crawl stance
    vx_max, wz_max = VX_MAX, WZ_MAX                     # unit1.py overrides these two and pose()

    def __init__(self, dt=0.02):
        self.dt = dt
        self.start_from(None)

    def pose(self, phase, vx, wz, amount, order=FORWARD):
        return crawl_pose(phase, vx, wz, amount, order)

    def start_from(self, q):
        """q: 12 measured joint angles (JOINTS order), or None if the robot already is in the crawl stance."""
        if q is not None:
            q = [float(x) for x in q]
            if len(q) != 12 or not all(map(math.isfinite, q)):
                raise ValueError("start_from needs 12 finite joint angles")
        self._from, self._t = q, 0.0
        self.phase = self.amount = self.vx = self.wz = 0.0
        self.order = FORWARD

    @property
    def feet_down(self):
        """True when all four feet are planned on the ground under the hips and no step is under way."""
        return self.amount == 0.0 and self.vx == 0.0 and self.wz == 0.0

    def step(self, cmd):
        """Targets for this 20 ms step (JOINTS order)."""
        if self._from is not None:                      # not walking yet: cosine blend, feet stay on the ground
            self._t += self.dt
            u = min(1.0, self._t / self.START_S)
            k = 0.5 - 0.5 * math.cos(math.pi * u)
            out = [a + (b - a) * k for a, b in zip(self._from, self.pose(0.0, 0.0, 0.0, 0.0))]
            if u >= 1.0:
                self._from = None
            return out
        vx, wz = limit_command(cmd, self.vx_max, self.wz_max)
        go = vx != 0.0 or wz != 0.0
        order = BACK if vx < 0 else FORWARD
        if go and order != self.order:
            if self.feet_down:
                self.order = order
            else:
                vx, wz, go = 0.0, 0.0, False            # reversal: finish on four feet first
        out = self.pose(self.phase, self.vx, self.wz, self.amount, self.order)
        r = self.dt / PERIOD                            # full stride, sway and lift take one period
        if go or not self.feet_down:
            self.phase = (self.phase + r) % 1.0
        self.amount = min(1.0, self.amount + r) if go else max(0.0, self.amount - r)
        self.vx += max(-self.vx_max * r, min(self.vx_max * r, vx - self.vx))
        self.wz += max(-self.wz_max * r, min(self.wz_max * r, wz - self.wz))
        if not go and self.feet_down:
            self.phase = 0.0
        return out
