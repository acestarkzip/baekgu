"""Pure, simulation-only leader-following logic; no ROS or hardware I/O."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Sample:
    x: float
    stamp: float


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
