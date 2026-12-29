"""Simulation-only leg odometry adapter with explicit initial-frame alignment.

The 12 joint positions and local body angular velocity are simulated sensor
proxies. Roll and pitch are simulator orientation plus noise, not an IMU
attitude filter. Initial poses are assumed known, not estimated. No hardware,
ROS or global truth position is read by this module.
"""
from __future__ import annotations

import math

import numpy as np


class AlignedLegOdometry:
    """Align a relative LegOdometry instance into a declared planar frame."""

    def __init__(self, odom, initial_pose, seed, dt=0.02):
        initial = np.asarray(initial_pose, dtype=float)
        if initial.shape != (3,) or not np.isfinite(initial).all():
            raise ValueError("initial pose must have finite x, y, yaw")
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive")
        self.odom, self.initial, self.dt = odom, initial, float(dt)
        self.rng = np.random.default_rng(seed)
        self.joint_zero = self.rng.uniform(-0.03, 0.03, 12)
        self.gyro_bias = float(self.rng.choice((-0.002, 0.002)))

    def update(self, joint_angles, orientation_wxyz, angular_velocity_body):
        """Return planar (x, y, yaw) from noisy simulated proprioception.

        Body orientation is used only for noisy roll/pitch, never global yaw.
        The initial transform is a declared scenario assumption. The caller
        must keep ground-truth positions out of follower control.
        """
        q = np.asarray(joint_angles, dtype=float)
        quat = np.asarray(orientation_wxyz, dtype=float)
        gyro = np.asarray(angular_velocity_body, dtype=float)
        if q.shape != (12,) or quat.shape != (4,) or gyro.shape != (3,):
            raise ValueError("expected 12 joints, wxyz quaternion, body angular velocity")
        if not all(np.isfinite(a).all() for a in (q, quat, gyro)):
            raise ValueError("sensor proxy contains non-finite values")
        norm = float(np.linalg.norm(quat))
        if norm < 1e-9:
            raise ValueError("invalid orientation quaternion")
        w, x, y, z = quat / norm
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        roll += float(self.rng.normal(0, 0.005))
        pitch += float(self.rng.normal(0, 0.005))
        if abs(pitch) >= 1.4:
            raise ValueError("pitch too large for Euler-rate approximation")
        measured_gyro = gyro + self.rng.normal(0, 0.002, 3)
        measured_gyro[2] += self.gyro_bias
        yaw_rate = (measured_gyro[1] * math.sin(roll) + measured_gyro[2] * math.cos(roll)) / math.cos(pitch)
        step = 2 * math.pi / 4096
        encoder = np.round((q - self.joint_zero) / step) * step
        # A zero velocity command alone does not prove that all feet are still.
        self.odom.update(encoder, roll, pitch, yaw_rate, standing=False, dt=self.dt)
        a, b, yaw0 = self.initial
        c, si = math.cos(yaw0), math.sin(yaw0)
        xmap = a + c * float(self.odom.x) - si * float(self.odom.y)
        ymap = b + si * float(self.odom.x) + c * float(self.odom.y)
        yawmap = math.atan2(math.sin(yaw0 + self.odom.yaw), math.cos(yaw0 + self.odom.yaw))
        result = np.array((xmap, ymap, yawmap), dtype=float)
        if not np.isfinite(result).all():
            raise ValueError("non-finite odometry estimate")
        return result
