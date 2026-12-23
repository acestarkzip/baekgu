"""profile_step against the 2026-12-22 unloaded hardware steps (no Isaac Lab): python3 test_servo_profile.py"""
import ast
import math
from pathlib import Path

import torch

src = Path(__file__).with_name("servo_model.py").read_text()
fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "profile_step")
ns = {"torch": torch}
exec(compile(ast.Module([fn], []), "servo_model.py", "exec"), ns)
profile_step = ns["profile_step"]


def step_response(accel, deg=10.0, vmax=5.0, dt=0.005, T=0.6):
    tgt = torch.tensor([math.radians(deg)])
    sp, v = torch.zeros(1), torch.zeros(1)
    xs, vs = [], []
    for _ in range(int(T / dt)):
        sp, v = profile_step(sp, v, tgt, torch.tensor([accel]), vmax, dt)
        xs.append(sp.item()); vs.append(v.item())
    t10 = next(k for k, x in enumerate(xs) if x >= 0.1 * tgt.item()) * dt
    t90 = next(k for k, x in enumerate(xs) if x >= 0.9 * tgt.item()) * dt
    return max(vs), t90 - t10, xs[-1] - tgt.item()


# hardware, ID 2, +-10 deg: reg85=50 -> peak 1.23 rad/s, 10-90 % 0.168-0.179 s; reg85=150 -> 1.84, 0.103-0.110 s
for accel, peak_hw, rise_lo, rise_hi in [(8.7, 1.23, 0.168, 0.179), (19.5, 1.84, 0.103, 0.110)]:
    peak, rise, err = step_response(accel)
    print(f"accel {accel}: peak {peak:.2f} (hw {peak_hw}), 10-90 {rise:.3f} s (hw {rise_lo}-{rise_hi}), final err {err:.1e}")
    assert abs(peak - peak_hw) / peak_hw < 0.05, peak
    assert rise_lo - 0.025 <= rise <= rise_hi + 0.01, rise       # model is a little faster than hw (slower braking seen)
    assert abs(err) < 1e-6
# large move: speed cap 5.0 rad/s like the +-90 deg swing (cruise 4.9-5.0)
peak, _, _ = step_response(19.5, deg=180, T=1.5)
assert abs(peak - 5.0) < 1e-6, peak
print("servo profile tests: OK")
