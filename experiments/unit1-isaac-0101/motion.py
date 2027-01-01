import math

import numpy as np
from reference import commands, limits, w

g = w.gait


def motion(mode, speed, height, seconds, sway):
    qs = []
    cut = 0.0
    for i in range(round((seconds + 1) * 50)):
        t = max(0.0, i * 0.02 - 1.0)
        p = t / g.PERIOD
        ramp = min(1.0, p)
        if mode == "stop":
            ramp = min(ramp, max(0.0, (seconds - 3 - t) / g.PERIOD))
        vx = {"forward": speed, "reverse": -speed, "stop": speed}.get(mode, 0.0) * ramp
        wz = {"cw": -0.095, "ccw": 0.095}.get(mode, 0.0) * ramp
        vy = {"left": 0.009, "right": -0.009}.get(mode, 0.0) * ramp
        order = g.BACK if mode == "reverse" else g.FORWARD
        if mode == "hold":
            ramp = 0.0
        raw = g.crawl_pose(p, vx, wz, ramp, order, height=height - w.FOOT, sway=sway, duty=0.8)
        if vy:
            # Experimental transverse toe trajectory using the same stance/swing timing.
            raw = []
            for leg in g.LEGS:
                phase = (p - order.index(leg) * 0.25 - 0.025) % 1
                if phase < 0.2:
                    u = phase / 0.2
                    stride = u - math.sin(2 * math.pi * u) / (2 * math.pi) - 0.5
                    lift = 0.0075 * (1 - math.cos(2 * math.pi * u))
                else:
                    stride, lift = 0.5 - (phase - 0.2) / 0.8, 0.0
                y = (
                    (g.YO if leg[0] == "l" else -g.YO)
                    + sway * ramp * math.sin(2 * math.pi * p)
                    + vy * g.PERIOD * 0.8 * stride
                )
                raw += g.ik(leg, 0.0, y, -height + w.FOOT + lift * ramp)
        q, c = w.cut(np.array(raw), limits)
        cut = max(cut, float(c))
        qs.append(q)
    q = np.stack(qs)
    motor = q.copy()
    motor[:, w.N] = w.knee_servo(q[:, w.T], q[:, w.N])
    assert np.isfinite(motor).all() and (q >= limits[:, 0] - 1e-5).all() and (q <= limits[:, 1] + 1e-5).all()
    assert (motor[:, w.N] >= w.CRANK[0] - 1e-5).all() and (
        motor[:, w.N] <= np.minimum(w.CRANK[1], q[:, w.T]) + 1e-5
    ).all()
    return q, motor, cut


if __name__ == "__main__":
    for name in ("forward", "reverse", "hold", "stop", "cw", "ccw", "left", "right"):
        a, b, c = motion(name, 0.033, 0.235, 14, 0.012)
        if name == "forward":
            x, y = commands()
            assert np.allclose(a, x) and np.allclose(b, y)
        print(name, c, np.abs(np.diff(b, axis=0)).max())
