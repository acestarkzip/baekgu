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


# moving target: the policy sends a new target every 20 ms. The setpoint speed must never change by more
# than accel * dt per physics step (it stopped dead on the target until 2026-12-23).
def track(accel, period, lift, dt=0.005, cycles=10, vmax=5.0):
    sp, v, a = torch.zeros(1), torch.zeros(1), torch.tensor([accel])
    worst, err = 0.0, []
    for k in range(int(cycles * period / dt)):
        s = (k // 4 * 0.02 / period) % 1.0                    # gait_prior knee lift: half sine in the swing half
        tgt = torch.tensor([-lift * math.sin(math.pi * (s - 0.5) / 0.5) if s >= 0.5 else 0.0])
        v0 = v.clone()
        sp, v = profile_step(sp, v, tgt, a, vmax, dt)
        worst = max(worst, abs((v - v0).item()) / dt)
        err.append((sp - tgt).item() ** 2)
    return worst, math.sqrt(sum(err[len(err) // 2:]) / (len(err) - len(err) // 2))


for accel in (8.7, 19.5, 30.0, 45.0, 60.0):
    for period, lift in ((0.5, 0.40), (0.8, 0.30)):
        worst, rms = track(accel, period, lift)
        print(f"moving target, period {period} s, lift {lift}: accel limit {accel}, peak {worst:.1f} rad/s^2, rms error {rms:.3f} rad")
        assert worst <= accel * 1.001, (accel, worst)
print("servo profile tests: OK")
