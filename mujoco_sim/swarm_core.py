"""Pure, simulation-only leader-following logic; no ROS or hardware I/O."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Sample:
    x: float
    stamp: float


class ClockProgressWatchdog:
    """Detect a missing, frozen, or backwards simulation clock using wall time.

    A duplicate timestamp does not refresh the watchdog. A timeout, backwards
    or invalid clock latches a fault: construct a new watchdog only on an
    explicit simulation restart. This is not a physical emergency stop.
    """

    def __init__(self, timeout=0.30):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        self.timeout = timeout
        self.last_stamp = None
        self.last_progress_wall = None
        self.fault = False

    def observe(self, stamp, wall_now):
        if self.fault:
            return False
        if not math.isfinite(stamp) or not math.isfinite(wall_now):
            self.fault = True
            return False
        if self.last_progress_wall is not None and wall_now < self.last_progress_wall:
            self.fault = True
            return False
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.fault = True
            return False
        if self.last_stamp is None or stamp > self.last_stamp:
            self.last_stamp = stamp
            self.last_progress_wall = wall_now
            return True
        return False

    def healthy(self, wall_now):
        if self.fault or self.last_progress_wall is None:
            return False
        if not math.isfinite(wall_now):
            self.fault = True
            return False
        age = wall_now - self.last_progress_wall
        if age < 0 or age > self.timeout:
            self.fault = True
            return False
        return True


def follower_command(now, leader, follower, *, timeout=0.30, gap_goal=0.8,
                     stop_gap=0.6, feedforward=0.06, gain=0.25, max_speed=0.10):
    """Return (vx, reason); positions are ideal simulated x, not estimates.

    The time and sample stamps must use the same simulation clock. A missing,
    stale, future, or non-finite input never commands motion.
    """
    if not math.isfinite(now):
        return 0.0, "invalid_clock"
    for sample in (leader, follower):
        if sample is None:
            return 0.0, "missing_pose"
        if not math.isfinite(sample.x) or not math.isfinite(sample.stamp):
            return 0.0, "invalid_pose"
        age = now - sample.stamp
        if age < -1e-6 or age > timeout:
            return 0.0, "stale_pose"
    gap = leader.x - follower.x
    if gap < stop_gap:
        return 0.0, "too_close"
    speed = max(0.0, min(max_speed, feedforward + gain * (gap - gap_goal)))
    return speed, "follow"


def guarded_follower_command(moving, watchdog, wall_now, sim_now, leader, follower):
    """Simulation command with an independently monitored ROS clock."""
    if not moving:
        return 0.0, "stand"
    if not watchdog.healthy(wall_now):
        return 0.0, "stale_clock"
    return follower_command(sim_now if sim_now is not None else float("nan"), leader, follower)
