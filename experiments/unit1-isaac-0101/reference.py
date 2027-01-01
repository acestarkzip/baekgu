import math
import sys
from pathlib import Path

import numpy as np

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W / "mujoco_sim"))
import weight_test as w

links, joints = w.read_urdf()
w.setup_gait(joints)
limits = np.array([joints[j]["range"] for j in w.JOINTS])


def commands(speed=0.033, height=0.235, seconds=14, sway=0.012, duty=0.8):
    out = []
    for i in range(round((seconds + 1) * 50)):
        t = max(0.0, i * 0.02 - 1.0)
        ramp = min(1.0, t / w.gait.PERIOD)
        q = w.gait.crawl_pose(t / w.gait.PERIOD, speed * ramp, 0.0, ramp, height=height - w.FOOT, sway=sway, duty=duty)
        q, _ = w.cut(np.array(q), limits)
        out.append(q)
    q = np.stack(out)
    motor = q.copy()
    motor[:, w.N] = w.knee_servo(q[:, w.T], q[:, w.N])
    assert np.isfinite(motor).all() and (q >= limits[:, 0] - 1e-5).all() and (q <= limits[:, 1] + 1e-5).all()
    assert (motor[:, w.N] >= w.CRANK[0] - 1e-5).all() and (
        motor[:, w.N] <= np.minimum(w.CRANK[1], q[:, w.T]) + 1e-5
    ).all()
    return q, motor


def linkage(t, k):
    import torch

    u = t + k + math.pi / 2 + math.radians(8.734)
    y = 130 * t.sin() + 24.013 * u.cos()
    z = -130 * t.cos() + 24.013 * u.sin()
    r = (y * y + z * z).sqrt()
    c = ((r * r + 27**2 - 131**2) / (54 * r)).clamp(-1, 1)
    crank = torch.atan2(z, y) + c.acos() - math.pi / 4
    # Common rotation of the two links rotates the crank 1:1.
    dy = -24.013 * u.sin()
    dz = 24.013 * u.cos()
    b = (y * dz - z * dy) / r.square() - (1 + (131**2 - 27**2) / r.square()) * (y * dy + z * dz) / (
        54 * r * (1 - c * c).clamp_min(1e-12).sqrt()
    )
    return crank, b


if __name__ == "__main__":
    import torch

    q, m = commands()
    t, k = q[:, w.T], q[:, w.N]
    c, b = linkage(torch.tensor(t), torch.tensor(k))
    s1, s2 = w.slopes(t, k)
    err = max(abs(b.numpy() - s2).max(), abs(s1 - 1).max(), abs(c.numpy() - m[:, w.N]).max())
    print("targets", len(q), "error", err, "start", q[0], "mass", w.robot_mass(links))
    assert err < 1e-6


def servo_profile(sp, v, g, dv, dt):
    """Advance a motor target. dv is the speed increment per step, dv / dt is acceleration."""
    import torch

    e = g - sp
    want = e.sign() * ((0.25 * dv.square() + 2 * (dv / dt) * e.abs()).sqrt() - 0.5 * dv).clamp_max(5.0)
    nv = v + (want - v).clamp(-dv, dv)
    nxt = sp + nv * dt
    land = ((g - nxt) * e <= 0) & (v.abs() <= dv)
    sp = torch.where(land, g, nxt)
    v = torch.where(land, 0.0, nv)
    return sp, v
