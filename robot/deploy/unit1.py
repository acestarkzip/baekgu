"""BAEKGU unit 1 on the robot: original Yertle leg lengths + STS3215-C018. Standard library only, no hardware access.

crawl_gait.py, servo_map.py and the limits in supervisor.py and body_state.py describe the D2 leg that the training uses.
Unit 1 is a different leg: the D2 zero-jig pose is beyond its knee stop and the D2 knee table is off by up to 12 degrees.
The walking loop of unit 1 takes everything from here:

    sup, body, gait, smap = unit1.supervisor(), unit1.body(), unit1.Crawl(), unit1.servo_map("calibration.csv")
    prepare_servos(buses, accel=254, torque_limit=unit1.TORQUE_LIMIT)          # must return no problem
    gait.start_from(q)
    every 20 ms:
        care = body.update(...); state, cmd, why = sup.step(..., slow=care.slow, rest=care.rest)
        targets, cut = unit1.clamp_targets(dict(zip(JOINTS, sup.sit_target or gait.step(cmd))))
        counts = smap.to_counts(targets)                                      # ValueError: torque OFF on both buses

Angles as in simulation/yertle_c018: 0 = leg straight down, thigh + = knee backward, knee - = bent. Numbers come from the
CAD and the URDF (test_unit1_config.py compares them). Simulation only; fit, load, heat and the stops are NOT measured.
"""
from __future__ import annotations

import math

import crawl_gait
from body_state import BodyState, CareLimits
from crawl_gait import FORWARD, JOINTS, CrawlController, crawl_limits
from safety import Limits
from servo_map import READ_MARGIN, ServoMap, joint_axis
from supervisor import Supervisor

# ------------------------------------------------------------------ dimensions (m) and limits (rad)
FOOT = 0.011                                            # foot radius


class Leg:
    L1, L2, YO = 0.130, 0.12405, 0.0382569              # thigh, knee to foot centre, shoulder axis to leg plane
    HIP = {"lf": (0.11968, 0.039), "rf": (0.11968, -0.039), "lb": (-0.11968, 0.039), "rb": (-0.11968, -0.039)}
    TX = dict.fromkeys(crawl_gait.LEGS, 0.0)


SHOULDER_IN, SHOULDER_OUT = 0.0873, 0.3491              # 5 deg towards the body, 20 deg away from it
THIGH, KNEE = (0.2443, 1.0996), (-2.3670, -0.8674)      # outer box; the knee servo limits both together:
CRANK = (math.radians(-12), math.radians(34))           # knee servo angle, and it stays below
COUPLE = math.radians(45)                               # thigh servo angle + 45 deg (printed stop: 49 deg)
STANCE = {"shoulder": 0.0, "thigh": 0.5179, "knee": -1.0634}       # zero jig = the pose of the assembled STEP (hip 230 mm)
CROUCH = {"shoulder": 0.0, "thigh": 0.5887, "knee": -1.2098}       # SIT ends here: hip 220 mm, feet stay in place

TORQUE_LIMIT = 400                                      # register 48: 40 % of stall. Registers reset to 100 % at power-on
SLOW_TEMP_C, REST_TEMP_C, STOP_TEMP_C = 42.0, 48.0, 50  # PLA parts


# ------------------------------------------------------------------ knee linkage
def knee_servo(thigh, knee):
    """Joint angles -> knee servo angle in the CAD frame (rad). Rocker 27, long link 131, shin pin 24.013 mm."""
    w, u = thigh - math.pi / 2, thigh + knee + math.pi / 2 + math.radians(8.734)
    y, z = 130 * math.cos(w) + 24.013 * math.cos(u), 130 * math.sin(w) + 24.013 * math.sin(u)
    r = math.hypot(y, z)
    return math.atan2(z, y) + math.acos(max(-1.0, min(1.0, (27 ** 2 + r * r - 131 ** 2) / (54 * r)))) - math.pi / 4


def crank_range(thigh):
    """Knee servo angles allowed at this thigh angle."""
    return CRANK[0], min(CRANK[1], thigh - math.pi / 4 + COUPLE)


def knee_angle(thigh, crank):
    """Inverse of knee_servo. The servo turns the same way as the knee straightens, so bisection is enough."""
    lo, hi = KNEE[0] - 2 * READ_MARGIN, KNEE[1] + 2 * READ_MARGIN
    if not knee_servo(thigh, lo) <= crank <= knee_servo(thigh, hi):
        return math.nan
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if knee_servo(thigh, mid) < crank else (lo, mid)
    return (lo + hi) / 2


def joint_range(name):
    """Outer box of one joint. Inward is a negative roll on the left legs and a positive one on the right."""
    axis = joint_axis(name)
    if axis == "shoulder":
        return (-SHOULDER_IN, SHOULDER_OUT) if name[0] == "l" else (-SHOULDER_OUT, SHOULDER_IN)
    return THIGH if axis == "thigh" else KNEE


def clamp_targets(q):
    """{joint: rad} for 12 joints -> (reachable targets, {joint: rad cut off}). NaN raises, as in servo_map."""
    out = {}
    for name, x in q.items():
        lo, hi = joint_range(name)
        if math.isnan(float(x)):
            raise ValueError(f"{name}: target is NaN")
        out[name] = min(hi, max(lo, float(x)))
    for leg in crawl_gait.LEGS:
        th, name = out[f"{leg}_thigh"], f"{leg}_shin"
        lo, hi = crank_range(th)
        c = knee_servo(th, out[name])
        if not lo <= c <= hi:
            out[name] = knee_angle(th, min(hi, max(lo, c)))
    return out, {n: float(q[n]) - x for n, x in out.items() if x != q[n]}


class Linkage:
    """Same interface as servo_map.Linkage, from the formula instead of the D2 table."""
    stance = STANCE
    m0 = knee_servo(STANCE["thigh"], STANCE["knee"])

    def motor(self, qt, qk):
        """Refuses what the leg cannot do: counts must never push a servo into the printed stop."""
        c, (lo, hi) = knee_servo(qt, qk), crank_range(qt)
        if not (THIGH[0] - 1e-6 <= qt <= THIGH[1] + 1e-6 and lo - 1e-6 <= c <= hi + 1e-6):
            raise ValueError(f"pose outside the unit 1 range: thigh {qt:.3f}, knee {qk:.3f}, knee servo {math.degrees(c):.1f} deg")
        return c

    def knee_reading(self, qt, m_measured):
        """Knee angle for a measured servo angle; NaN when more than READ_MARGIN outside the range."""
        if not (math.isfinite(qt) and math.isfinite(m_measured) and THIGH[0] - READ_MARGIN <= qt <= THIGH[1] + READ_MARGIN):
            return math.nan
        lo, hi = crank_range(qt)
        return knee_angle(qt, m_measured) if lo - READ_MARGIN <= m_measured <= hi + READ_MARGIN else math.nan


class Map(ServoMap):
    def to_counts(self, q):
        for name, x in q.items():
            lo, hi = joint_range(name)
            if not lo - 1e-6 <= x <= hi + 1e-6:
                raise ValueError(f"{name}: {x:.3f} rad outside {lo:.3f}..{hi:.3f}")
        return super().to_counts(q)


def servo_map(calibration):
    """calibration: CSV of `capture_zero.py --robot unit1` (a D2 one is refused) or {(leg, axis): Cal}."""
    return Map(calibration, Linkage())


# ------------------------------------------------------------------ gait, supervisor, body state
class Crawl(CrawlController):
    vx_max, wz_max = 0.05, 0.095                        # m/s, rad/s: the stride stays inside the leg range
    HEIGHT, SWAY, LIFT = 0.235, 0.016, 0.015            # m; 25 mm lifts higher but tips over (experiments/unit1-runtime-0101)

    def pose(self, phase, vx, wz, amount, order=FORWARD):
        return crawl_gait.crawl_pose(phase, vx, wz, amount, order, height=self.HEIGHT - FOOT, sway=self.SWAY, lift=self.LIFT, geo=Leg)


def supervisor():
    servo = Limits(max_temp_c=STOP_TEMP_C, volt_hold_s=0.5, volt_hold_n=3)
    return Supervisor(range(1, 13), crawl_limits(Crawl.vx_max, Crawl.wz_max, servo=servo), joint_names=JOINTS, crouch=CROUCH)


def body():
    b = BodyState(JOINTS, CareLimits(slow_temp_c=SLOW_TEMP_C, rest_temp_c=REST_TEMP_C, resume_temp_c=SLOW_TEMP_C - 2))
    b.soft(TORQUE_LIMIT / 10)
    return b
