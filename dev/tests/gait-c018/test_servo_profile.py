"""profile_step against the 2026-12-22 unloaded hardware steps (no Isaac Lab): python3 test_servo_profile.py"""
import ast
import csv
import math
import sys
from pathlib import Path

import torch

src = Path(__file__).with_name("servo_model.py").read_text()
fns = [n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name in ("profile_step", "profile_step_linked")]
ns = {"torch": torch}
exec(compile(ast.Module(fns, []), "servo_model.py", "exec"), ns)
profile_step, profile_step_linked = ns["profile_step"], ns["profile_step_linked"]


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


# knee limits on the servo side: against the exact way (limit the crank angle from the D2 table, invert it for the knee)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hardware/deploy"))
from servo_map import Linkage  # noqa: E402

LK = Linkage()
SLOPE = {}
with open(Path(__file__).with_name("linkage") / "step_d/linkage_sweep_D2.csv") as f:
    for r in csv.DictReader(f):
        SLOPE[round(float(r["q_thigh_rad"]), 4), round(float(r["q_knee_rad"]), 4)] = float(r["dm_dthigh"]), float(r["dm_dknee"])
KEYS = torch.tensor(list(SLOPE), dtype=torch.float64)
VALS = torch.tensor(list(SLOPE.values()), dtype=torch.float64)


def trot_target(k, period=0.5, lift=0.40, swing=0.16):              # gait_prior reference at 0.3 m/s, new target every 20 ms
    s = (k // 4 * 0.02 / period) % 1.0
    u = (s % 0.5) / 0.5
    return (0.35 + swing * (2 * u - 1), -0.52) if s < 0.5 else (0.35 + swing * (1 - 2 * u), -0.52 - lift * math.sin(math.pi * u))


def linked(accel, dt=0.005, seconds=5.0):
    sp, v = torch.tensor([trot_target(0)], dtype=torch.float64), torch.zeros(1, 2, dtype=torch.float64)
    ex = torch.tensor([sp[0, 0].item(), float(LK.motor(sp[0, 0].item(), sp[0, 1].item()))], dtype=torch.float64)
    exv, jsp, jv = torch.zeros(2, dtype=torch.float64), sp.clone(), v.clone()
    acc, worst, d2, low, low_joint = torch.full((1, 2), accel, dtype=torch.float64), 0.0, [], 0.0, 0.0
    for k in range(int(seconds / dt)):
        th, kn = trot_target(k)
        tgt = torch.tensor([[th, kn]], dtype=torch.float64)
        a, b = VALS[(KEYS - sp).abs().sum(dim=1).argmin()]
        v0 = v.clone()
        sp, v = profile_step_linked(sp, v, tgt, acc, 5.0, dt, [0], [1], a.view(1, 1), b.view(1, 1))
        worst = max(worst, ((v - v0).abs() / dt).max().item())
        ex, exv = profile_step(ex, exv, torch.tensor([th, float(LK.motor(th, kn))], dtype=torch.float64), acc[0], 5.0, dt)
        exact = LK.knee_from_motor(ex[0].item(), ex[1].item())
        jsp, jv = profile_step(jsp, jv, tgt, acc, 5.0, dt)
        if k * dt >= 1.0:
            d2.append((sp[0, 1].item() - exact) ** 2)
            low, low_joint = min(low, sp[0, 1].item()), min(low_joint, jsp[0, 1].item())
    return worst, math.sqrt(sum(d2) / len(d2)), (-0.52 - low) / 0.40, (-0.52 - low_joint) / 0.40


for accel in (30.5, 40.0, 47.0):
    worst, rms, lift, lift_joint = linked(accel)
    print(f"servo-side limit {accel}: peak {worst:.1f} rad/s^2, knee within {rms:.3f} rad RMS of the exact linkage; "
          f"trot knee lift reaches {lift * 100:.0f} % (joint-side limit: {lift_joint * 100:.0f} %)")
    assert worst <= accel * 1.001 and rms < 0.02 and lift < lift_joint, (worst, rms, lift, lift_joint)
sp, v = torch.zeros(1, 2), torch.zeros(1, 2)                                # a still target is reached exactly
for _ in range(400):
    sp, v = profile_step_linked(sp, v, torch.tensor([[0.3, -0.4]]), torch.full((1, 2), 30.0), 5.0, 0.005, [0], [1],
                                torch.tensor([[0.79]]), torch.tensor([[1.07]]))
assert (sp - torch.tensor([[0.3, -0.4]])).abs().max() < 1e-6, sp
print("servo profile tests: OK")
