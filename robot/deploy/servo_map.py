"""BAEKGU joint angles <-> STS3215 encoder counts, through the D2 knee linkage.

Follows experiments/gait-c018/linkage/step_c/servo_zero_definition.md (stance-relative calibration):
    shoulder  n = n_ref + s * K * (q_shoulder - q_ref)
    thigh     n = n_ref + s * K * (q_thigh - q_ref)
    knee      n = n_ref + s * K * (m(q_thigh, q_knee) - m(stance))      K = 4096 / (2 pi)
m is the knee servo crank angle from the D2 linkage table (bilinear interpolation of
motor_relative_stance_rad). n_ref and s come from the calibration CSV, measured per leg at the
zero jig; nothing here assumes mirrored legs or encoder 2048. A blank calibration is refused.
Pure numpy, no hardware access. Linkage values are preliminary (pre-measurement CAD).

Commands and readings are treated differently. to_counts refuses a target outside the linkage table or
the count range, clamp_targets a NaN (ValueError: the loop must cut torque). to_joints never raises on a reading: a knee
pushed a little past the table edge is extrapolated, anything further is NaN, which supervisor.py turns
into a STOP. clamp_targets keeps policy targets inside the mechanical working range of the leg.

Everything here is the D2 leg (training and MuJoCo use it). Unit 1 is NOT a D2 leg: use unit1.py on the robot.
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
D2_CSV = HERE.parents[1] / "experiments/gait-c018/linkage/step_d/linkage_sweep_D2.csv"
K = 4096 / (2 * math.pi)
STANCE = {"shoulder": 0.0, "thigh": 0.35, "knee": -0.52}
LEGS = ("lf", "rf", "lb", "rb")
AXES = ("shoulder", "thigh", "knee")
COUNT_MIN, COUNT_MAX = 0, 4095   # single-turn position mode; confirm on the real servo (C2)
# rad; thigh and knee: working range of the leg CAD (PR 31), provisional stops 0.02 rad outside it.
# Same numbers as the training clip (experiments/gait-c018/apply_joint_range.py). Shoulder: training clip.
WORK_RANGE = {"shoulder": (-0.707, 0.707), "thigh": (-0.05, 0.70), "knee": (-1.20, -0.30)}
READ_MARGIN = 0.10               # rad past the knee table edge that a reading may be extrapolated


def joint_name(leg, axis):
    return f"{leg}_{'shin' if axis == 'knee' else axis}"


def joint_axis(name):
    """'lf_shin' -> 'knee'; raises on anything that is not one of the 12 joints."""
    leg, _, part = name.partition("_")
    axis = "knee" if part == "shin" else part
    if leg not in LEGS or axis not in AXES or part == "knee":
        raise ValueError(f"unknown joint {name}")
    return axis


def clamp_targets(q):
    """{joint_name: rad} -> (targets inside WORK_RANGE, {joint_name: rad cut off} for the changed ones)."""
    out, cut = {}, {}
    for name, x in q.items():
        lo, hi = WORK_RANGE[joint_axis(name)]
        x = float(x)
        if math.isnan(x):                       # max(lo, nan) is lo: a bad target must not become a pose
            raise ValueError(f"{name}: target is NaN")
        out[name] = min(hi, max(lo, x))
        if out[name] != x:
            cut[name] = x - out[name]
    return out, cut


class Linkage:
    """m(q_thigh, q_knee) on the regular D2 grid; out-of-grid poses raise."""
    stance = STANCE                  # zero-jig pose; ServoMap takes it from its linkage

    def __init__(self, path=D2_CSV):
        with open(path) as f:
            rows = list(csv.DictReader(f))
        self.th = np.array(sorted({float(r["q_thigh_rad"]) for r in rows}))
        self.kn = np.array(sorted({float(r["q_knee_rad"]) for r in rows}))
        self.m = np.full((len(self.th), len(self.kn)), np.nan)
        for r in rows:
            if r.get("valid_closure", "1") != "1":
                continue
            i = int(np.argmin(abs(self.th - float(r["q_thigh_rad"]))))
            j = int(np.argmin(abs(self.kn - float(r["q_knee_rad"]))))
            self.m[i, j] = float(r["motor_relative_stance_rad"])
        if np.isnan(self.m).any():
            raise ValueError(f"{path}: grid has invalid or missing points")
        d = np.diff(self.m, axis=1)
        if not ((d > 0).all() or (d < 0).all()):
            raise ValueError(f"{path}: crank angle not monotonic in knee angle (cannot invert)")
        self.m0 = float(self.motor(STANCE["thigh"], STANCE["knee"]))

    def _ij(self, g, x):
        if np.any(x < g[0] - 1e-9) or np.any(x > g[-1] + 1e-9):
            raise ValueError(f"pose outside the linkage table: {x} not in [{g[0]}, {g[-1]}]")
        i = np.clip(np.searchsorted(g, x) - 1, 0, len(g) - 2)
        return i, (x - g[i]) / (g[i + 1] - g[i])

    def motor(self, qt, qk):
        qt, qk = np.asarray(qt, float), np.asarray(qk, float)
        i, u = self._ij(self.th, qt)
        j, v = self._ij(self.kn, qk)
        m = self.m
        return ((1 - u) * (1 - v) * m[i, j] + u * (1 - v) * m[i + 1, j]
                + (1 - u) * v * m[i, j + 1] + u * v * m[i + 1, j + 1])

    def knee_reading(self, qt, m_measured):
        """Knee angle for a measured crank angle: knee_from_motor inside the table, the edge slope up to
        READ_MARGIN outside it, NaN beyond that or when the thigh is outside the table."""
        if not (np.isfinite(qt) and np.isfinite(m_measured) and self.th[0] <= qt <= self.th[-1]):
            return float("nan")
        lo, hi = float(self.motor(qt, self.kn[0])), float(self.motor(qt, self.kn[-1]))
        if min(lo, hi) <= m_measured <= max(lo, hi):
            return self.knee_from_motor(qt, m_measured)
        edge, inner, m_edge = ((self.kn[-1], self.kn[-2], hi) if abs(m_measured - hi) < abs(m_measured - lo)
                               else (self.kn[0], self.kn[1], lo))
        q = edge + (m_measured - m_edge) * (edge - inner) / (m_edge - float(self.motor(qt, inner)))
        return float(q) if abs(q - edge) <= READ_MARGIN else float("nan")

    def knee_from_motor(self, qt, m_target, tol=1e-6):
        """Invert m for the knee angle at a given thigh angle (bisection, monotonic branch)."""
        lo, hi = self.kn[0], self.kn[-1]
        mlo, mhi = self.motor(qt, lo), self.motor(qt, hi)
        if not min(mlo, mhi) - 1e-9 <= m_target <= max(mlo, mhi) + 1e-9:
            raise ValueError(f"crank angle {m_target:.3f} outside the table at thigh {qt:.3f}")
        rising = mhi > mlo
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if (self.motor(qt, mid) < m_target) == rising:
                lo = mid
            else:
                hi = mid
            if hi - lo < tol:
                break
        return 0.5 * (lo + hi)


@dataclass
class Cal:
    n_ref: int
    sign: int
    q_ref: float


def load_calibration(path, stance=STANCE):
    """leg,axis,...,reference_q_rad,reference_encoder_count,physical_sign rows (step_c template)."""
    cal, missing = {}, []
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        leg, axis = r["leg"].strip().lower(), r["axis"].strip().lower()
        n, s = r["reference_encoder_count"].strip(), r["physical_sign"].strip()
        if not n or s not in ("1", "-1", "+1"):
            missing.append(f"{leg}_{axis}")
            continue
        q = float(r["reference_q_rad"] or stance[axis])
        if abs(q - stance[axis]) > 1e-6:
            raise ValueError(f"{leg}_{axis}: calibration must be taken at the jig stance ({stance[axis]} rad)")
        cal[(leg, axis)] = Cal(int(n), int(s), q)
    missing += [f"{l}_{a}" for l in LEGS for a in AXES if (l, a) not in cal and f"{l}_{a}" not in missing]
    if missing:
        raise ValueError("calibration incomplete (measure at the zero jig first): " + ", ".join(sorted(set(missing))))
    return cal


class ServoMap:
    def __init__(self, calibration, linkage=None):
        self.link = linkage or Linkage()
        self.stance = self.link.stance
        self.cal = load_calibration(calibration, self.stance) if isinstance(calibration, (str, Path)) else calibration

    def to_counts(self, q: dict) -> dict:
        """{joint_name: rad} for all 12 joints -> {joint_name: encoder count}; raises if out of range."""
        out = {}
        for leg in LEGS:
            qt, qk = q[joint_name(leg, "thigh")], q[joint_name(leg, "knee")]
            rel = {"shoulder": q[joint_name(leg, "shoulder")] - self.stance["shoulder"],
                   "thigh": qt - self.stance["thigh"],
                   "knee": float(self.link.motor(qt, qk)) - self.link.m0}
            for axis in AXES:
                c = self.cal[(leg, axis)]
                n = int(round(c.n_ref + c.sign * K * rel[axis]))
                if not COUNT_MIN <= n <= COUNT_MAX:
                    raise ValueError(f"{joint_name(leg, axis)}: count {n} outside {COUNT_MIN}..{COUNT_MAX}")
                out[joint_name(leg, axis)] = n
        return out

    def to_joints(self, n: dict) -> dict:
        """Inverse of to_counts (telemetry): {joint_name: count} -> {joint_name: rad}. Never raises on a
        reading; a knee that cannot be resolved is NaN (see Linkage.knee_reading)."""
        out = {}
        for leg in LEGS:
            rel = {a: self.cal[(leg, a)].sign * (n[joint_name(leg, a)] - self.cal[(leg, a)].n_ref) / K for a in AXES}
            qt = self.stance["thigh"] + rel["thigh"]
            out[joint_name(leg, "shoulder")] = self.stance["shoulder"] + rel["shoulder"]
            out[joint_name(leg, "thigh")] = qt
            out[joint_name(leg, "knee")] = self.link.knee_reading(qt, self.link.m0 + rel["knee"])
        return out
