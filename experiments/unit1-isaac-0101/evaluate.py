"""Single simulation trial for Unit 1. No hardware or scheduler access."""

import argparse
import json
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--usd", type=Path, required=True)
parser.add_argument("--n", type=int, default=64)
parser.add_argument("--seconds", type=float, default=14.0)
parser.add_argument("--mass", type=float, default=2.6)
parser.add_argument("--speed", type=float, default=0.033)
parser.add_argument("--cap", type=float, default=0.4)
parser.add_argument("--hip_height", type=float, default=0.235)
parser.add_argument("--sway", type=float, default=0.012)
parser.add_argument("--dx", type=float, default=0.0)
parser.add_argument("--seed", type=int, default=9000)
parser.add_argument(
    "--mode", default="forward", choices=["forward", "reverse", "left", "right", "hold", "cw", "ccw", "stop"]
)
parser.add_argument("--stress", default="normal", choices=["normal", "weak05", "weak10", "weak15", "slick", "bias"])
parser.add_argument("--contact", choices=["default", "1mm"], default="default")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if (
    not args.usd.is_file()
    or args.n < 1
    or args.seconds < 3
    or not args.seconds.is_integer()
    or not 0.15 <= args.cap <= 1
):
    parser.error("Check USD, environment count, whole seconds >= 3 and torque cap")
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=False)
app = AppLauncher(args).app
import isaaclab.sim as sim
import numpy as np
import torch
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.utils import configclass
from motion import motion
from reference import limits, linkage, links, servo_profile, w

N = args.n

qpath, motor, cut = motion(args.mode, args.speed, args.hip_height, args.seconds, args.sway)
initial = dict(zip(w.JOINTS, map(float, qpath[0])))


@configclass
class SceneCfg(InteractiveSceneCfg):
    floor = AssetBaseCfg(
        prim_path="/World/Ground",
        spawn=sim.GroundPlaneCfg(
            physics_material=sim.RigidBodyMaterialCfg(static_friction=0.7, dynamic_friction=0.7, restitution=0.0)
        ),
    )
    robot = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim.UsdFileCfg(
            usd_path=str(args.usd.resolve()),
            rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=False, linear_damping=0.0, angular_damping=0.0),
            articulation_props=sim.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False, solver_position_iteration_count=8, solver_velocity_iteration_count=2
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, args.hip_height + 0.002), joint_pos=initial),
        actuators={
            "servos": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                stiffness=0.0,
                damping=0.0,
                effort_limit_sim=6.0,
                velocity_limit_sim=100.0,
                armature=0.018,
                friction=0.0,
            )
        },
    )


def main():
    dt = 0.001
    ctx = sim.SimulationContext(
        sim.SimulationCfg(
            dt=dt,
            device=args.device,
            render_interval=100,
            use_fabric=False,
            physx=sim.PhysxCfg(
                gpu_found_lost_aggregate_pairs_capacity=2**19,
                gpu_found_lost_pairs_capacity=2**17,
                gpu_total_aggregate_pairs_capacity=2**17,
                gpu_max_rigid_contact_count=2**20,
                gpu_max_rigid_patch_count=2**18,
                gpu_heap_capacity=2**24,
                gpu_max_soft_body_contacts=4096,
                gpu_max_particle_contacts=4096,
                friction_offset_threshold=0.0005,
                friction_correlation_distance=0.002,
            ),
        )
    )
    scene = InteractiveScene(SceneCfg(num_envs=N, env_spacing=3.0, replicate_physics=True))
    ctx.reset()
    bot = scene["robot"]
    view = bot.root_physx_view
    names = bot.joint_names
    idx = [names.index(n) for n in w.JOINTS]
    dev = ctx.device

    def ten(a):
        return torch.as_tensor(a, device=dev, dtype=torch.float32)

    ix = torch.tensor(idx, device=dev)
    rev = torch.argsort(ix)
    print("UNIT1", N, dev, names, bot.body_names, bot.is_fixed_base, flush=True)
    assert len(names) == 12 and bot.num_instances == N and not bot.is_fixed_base and len(bot.body_names) == 13
    lim = view.get_dof_limits()[:, idx].to(dev)
    print("limits", lim[0], flush=True)
    assert torch.allclose(lim, ten(limits).expand_as(lim), atol=1e-4)
    mass = view.get_masses().clone()
    target = torch.tensor([links[k]["mass"] for k in bot.body_names])
    print("mass", mass[0], mass[0].sum(), flush=True)
    assert torch.allclose(mass.cpu(), target.expand_as(mass.cpu()), atol=1e-5)
    assert args.mass >= w.robot_mass(links)
    mass[:, bot.body_names.index("base_link")] += args.mass - w.robot_mass(links)
    ids = torch.arange(N, dtype=torch.int32)
    # Instanced collider prims did not accept the USD-level override.
    offsets = view.get_contact_offsets().clone()
    rest = view.get_rest_offsets().clone()
    assert offsets.shape == (N, 5) and torch.isfinite(offsets).all()
    if args.contact == "1mm":
        view.set_rest_offsets(torch.zeros_like(rest), ids)
        view.set_contact_offsets(torch.full_like(offsets, 0.001), ids)
        assert (view.get_contact_offsets() - 0.001).abs().max() < 1e-7
        assert view.get_rest_offsets().abs().max() < 1e-7
    actual = dict(
        initial=offsets[0].tolist(),
        actual=view.get_contact_offsets()[0].tolist(),
        rest=view.get_rest_offsets()[0].tolist(),
    )
    (out / "offsets.json").write_text(json.dumps(actual, allow_nan=False))
    view.set_masses(mass, ids)
    assert (view.get_masses().sum(1) - args.mass).abs().max() < 1e-4
    if args.dx:
        com = view.get_coms().clone()
        i = bot.body_names.index("base_link")
        com[:, i, 0] += args.dx * 0.001
        view.set_coms(com, ids)
        assert (view.get_coms()[:, i, 0] - com[:, i, 0]).abs().max() < 1e-6
    draws = []
    for seed in range(args.seed, args.seed + N):
        rng = np.random.default_rng(seed)
        draws.append((rng.uniform(0.5, 0.9), rng.uniform(-0.03, 0.03, 12), w.ACCEL * rng.uniform(0.92, 1.1, 12)))
    mu, zero, acc = zip(*draws)
    if args.stress == "slick":
        mu = [0.2 + (m - 0.5) * 0.375 for m in mu]
    if args.stress == "bias":
        zero = np.array(zero) * 1.5
    strength = {"weak05": 0.95, "weak10": 0.90, "weak15": 0.85}.get(args.stress, 1.0)
    mat = view.get_material_properties().clone()
    mat[:, :, :2] = torch.tensor(mu)[:, None, None]
    mat[:, :, 2] = 0
    view.set_material_properties(mat, ids)
    assert torch.allclose(view.get_material_properties()[:, :, 0], mat[:, :, 0], atol=1e-4)
    root = bot.data.default_root_state.clone()
    root[:, :3] += scene.env_origins
    bot.write_root_pose_to_sim(root[:, :7])
    bot.write_root_velocity_to_sim(root[:, 7:])
    q0 = bot.data.default_joint_pos.clone()
    assert (q0[:, ix] - ten(qpath[0])).abs().max() < 1e-5
    bot.write_joint_state_to_sim(q0, torch.zeros_like(q0))
    scene.reset()
    print("READY", N, args.mass, "q0", q0[0, ix], flush=True)
    zero = ten(np.array(zero))
    dv = ten(np.array(acc)) * dt
    goals = ten(motor)
    sp = goals[0] + zero
    v = torch.zeros_like(sp)
    sq = torch.zeros_like(sp)
    full = torch.zeros_like(sp)
    low = ten([1.0] * N)
    tilt = ten([0.0] * N)
    fell = low < 0
    out_of_range = fell.clone()
    coupled = fell.clone()
    firstfall = torch.full((N,), -1, dtype=torch.int32, device=dev)
    firstlink = firstfall.clone()
    block = torch.zeros_like(sq)
    peakblock = torch.zeros_like(sq)
    count = 0

    def yaw():
        a, b, c, e = bot.data.root_quat_w.unbind(1)
        return torch.atan2(2 * (a * e + b * c), 1 - 2 * (c * c + e * e))

    for k in range(len(motor) * 20):
        g = goals[max(0, k - 43) // 20] + zero
        sp, v = servo_profile(sp, v, g, dv, dt)
        q = bot.data.joint_pos[:, ix]
        qd = bot.data.joint_vel[:, ix]
        t = q[:, 1::3]
        knee = q[:, 2::3]
        c, b = linkage(t, knee)
        coupled |= ((c < w.CRANK[0] - 1e-4) | (c > w.CRANK[1] + 1e-4) | (c > t + 1e-4)).any(1)
        firstlink = torch.where(coupled & (firstlink < 0), k, firstlink)
        out_of_range |= ((q < lim[:, :, 0] - 0.001) | (q > lim[:, :, 1] + 0.001)).any(1)
        q[:, 2::3] = c
        qd[:, 2::3] = qd[:, 1::3] + b * qd[:, 2::3]
        cap = strength * w.STALL * (1 - qd.abs() / w.VMAX).clamp(0.15, args.cap)
        tau = (w.KP * (sp - q) - w.KD * qd).clamp(-cap, cap)
        jt = tau.clone()
        jt[:, 1::3] += tau[:, 2::3]
        jt[:, 2::3] *= b
        bot.set_joint_effort_target(jt[:, rev])
        scene.write_data_to_sim()
        ctx.step(render=False)
        scene.update(dt)
        pos = bot.data.root_pos_w - scene.env_origins
        if k == 1000:
            x0 = pos[:, 0].clone()
            y0 = pos[:, 1].clone()
            yaw0 = yaw()
        if k == len(motor) * 20 - 2000:
            before = pos[:, :2].clone()
        if k >= 1000:
            block += tau.square()
            if (k + 1) % 1000 == 0:
                peakblock = torch.maximum(peakblock, block)
                block.zero_()
        angle = (1 - 2 * bot.data.root_quat_w[:, 1:3].square().sum(1)).clamp(-1, 1).acos().rad2deg()
        tilt = torch.maximum(tilt, angle)
        fell |= (angle > 35) | (pos[:, 2] < 0.12)
        firstfall = torch.where(fell & (firstfall < 0), k + 1, firstfall)
        if k >= 500:
            sq += tau.square()
            full += tau.abs() >= strength * args.cap * w.STALL - 1e-6
            low = torch.minimum(low, pos[:, 2])
            count += 1
        if k % 1000 == 999:
            with (out / "progress.csv").open("a") as fp:
                print(
                    k + 1,
                    int(fell.sum()),
                    int(out_of_range.sum()),
                    int(coupled.sum()),
                    float(pos[:, 2].mean()),
                    float((sq / count).sqrt().max() / w.RATED * 100),
                    sep=",",
                    file=fp,
                )
            print("STEP", k + 1, "falls", int(fell.sum()), "height", float(pos[:, 2].mean()), flush=True)
            assert torch.isfinite(pos).all() and torch.isfinite(sq).all()
    rms = (sq / count).sqrt() / w.RATED * 100
    worst = rms.max(1)
    metrics = dict(
        distance_m=pos[:, 0] - x0,
        lowest_m=low,
        tilt_deg=tilt,
        rms_pct=worst.values,
        at_cap_pct=full.amax(1) * 100 / count,
    )
    dy = pos[:, 1] - y0
    angle = yaw() - yaw0
    turn = torch.atan2(angle.sin(), angle.cos())
    drift = (pos[:, :2] - before).norm(dim=1)
    dx = metrics["distance_m"]
    moved = {
        "forward": dx > 0,
        "reverse": dx < 0,
        "left": dy > 0,
        "right": dy < 0,
        "cw": turn < 0,
        "ccw": turn > 0,
        "stop": (dx > 0) & (drift < 0.01),
        "hold": (dx.square() + dy.square()) < 0.01**2,
    }[args.mode]
    block_max = (peakblock / 1000).sqrt() / w.RATED * 100
    metrics.update(delta_y_m=dy, yaw_rad=turn, drift2s_m=drift, peak_1s_pct=block_max.amax(1))
    import csv

    with (out / "motors.csv").open("w") as fp:
        writer = csv.writer(fp)
        writer.writerow(["joint", "mean_rms_pct", "max_rms_pct", "peak_1s_pct", "mean_integral_Nm2s"])
        writer.writerows(
            zip(
                w.JOINTS,
                rms.mean(0).tolist(),
                rms.amax(0).tolist(),
                block_max.amax(0).tolist(),
                (sq.mean(0) * dt).tolist(),
            )
        )
    data = dict(
        contact=args.contact,
        mode=args.mode,
        stress=args.stress,
        strength=strength,
        cut_rad=cut,
        direction_or_stop_fail=int((~moved).sum()),
        peak_1s_pct=float(block_max.max()),
        n=N,
        base_dx_mm=args.dx,
        sway=args.sway,
        hip_height=args.hip_height,
        mass=args.mass,
        seconds=args.seconds,
        speed=args.speed,
        cap=args.cap,
        seed=args.seed,
        falls=int(fell.sum()),
        joint_out=int(out_of_range.sum()),
        coupling_out=int(coupled.sum()),
        overload=int((worst.values > 100).sum()),
        mean={k: float(v.mean()) for k, v in metrics.items()},
        minimum_height=float(low.min()),
        max_rms=float(worst.values.max()),
        p95_rms=float(worst.values.quantile(0.95)),
    )
    import csv

    with (out / "events.csv").open("w") as ef:
        wr = csv.writer(ef)
        wr.writerow(["seed", "mu", "first_link_ms", "first_fall_ms"])
        for j, (a, h, l) in enumerate(zip(mu, firstlink.tolist(), firstfall.tolist())):
            wr.writerow([args.seed + j, a, h, l])
    with (out / "samples.csv").open("w") as f:
        wr = csv.writer(f)
        wr.writerow(["seed", "fell", "joint_out", "coupling_out", "worst_joint", *metrics])
        for i, row in enumerate(
            zip(
                fell.tolist(),
                out_of_range.tolist(),
                coupled.tolist(),
                worst.indices.tolist(),
                *[v.tolist() for v in metrics.values()],
            )
        ):
            wr.writerow([args.seed + i, *row[:3], w.JOINTS[row[3]], *row[4:]])
    (out / "result.json").write_text(json.dumps(data, allow_nan=False, indent=2))
    print(data, flush=True)


if __name__ == "__main__":
    try:
        main()
    finally:
        app.close()
