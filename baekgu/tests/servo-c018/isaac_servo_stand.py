"""BAEKGU: compare servo limits standing in Isaac Lab (GUI). Run from the repo root: $LAB/isaaclab.sh -p baekgu/tests/servo-c018/isaac_servo_stand.py

Note: applied_torque of an implicit actuator is an estimate (stiffness x error, clipped), so it is not a load measurement."""
import argparse, os, sys
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=30.0)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

import math, torch
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg
sys.path.insert(0, os.getcwd())
from isaac_lab.yertle_cfg import YERTLE_CFG

KGCM, RPM = 0.0980665, 2 * math.pi / 60
SERVOS = [  # name, stall N·m, rated N·m, rad/s   (left -> right in the viewport)
    ("Yertle", 3.0, None, 10.0),
    ("C018", 30.0 * KGCM, 10.0 * KGCM, 45 * RPM),
    ("C001", 19.5 * KGCM, 5.0 * KGCM, 45 * RPM),
    ("C046", 14.4 * KGCM, 4.8 * KGCM, 106 * RPM),
]

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=0.005, device=args.device))
sim.set_camera_view([0.9, -1.6, 0.7], [0.0, 0.6, 0.1])
g = sim_utils.GroundPlaneCfg(); g.func("/World/ground", g)
l = sim_utils.DomeLightCfg(intensity=2500.0); l.func("/World/light", l)

robots = []
for i, (name, stall, rated, vel) in enumerate(SERVOS):
    cfg = YERTLE_CFG.replace(prim_path=f"/World/{name}")
    cfg.init_state = cfg.init_state.replace(pos=(0.0, 0.4 * i, 0.25))
    cfg.actuators = {"legs": ImplicitActuatorCfg(
        joint_names_expr=[".*_shoulder", ".*_thigh", ".*_shin"],
        effort_limit_sim=stall, velocity_limit_sim=vel, stiffness=25.0, damping=0.5)}
    robots.append((name, rated, Articulation(cfg)))

sim.reset()
dt = sim.get_physics_dt()
print("왼쪽부터:", ", ".join(n for n, *_ in SERVOS), "| 5초 서기 -> 이후 앉았다 일어서기 반복")
peaks = {n: 0.0 for n, *_ in SERVOS}
t, k = 0.0, 0
while app.is_running() and t < args.seconds:
    s = 0.0 if t < 5.0 else 0.5 * (1 - math.cos(2 * math.pi * (t - 5.0) / 1.5))
    for name, rated, r in robots:
        tgt = r.data.default_joint_pos.clone()
        names = r.data.joint_names
        for j, jn in enumerate(names):
            if jn.endswith("thigh"): tgt[:, j] -= 0.35 * s
            if jn.endswith("shin"): tgt[:, j] += 0.55 * s
        r.set_joint_position_target(tgt)
        r.write_data_to_sim()
    sim.step()
    for name, rated, r in robots:
        r.update(dt)
        peaks[name] = max(peaks[name], r.data.applied_torque.abs().max().item())
    t += dt; k += 1
    if k % int(1.0 / dt) == 0:
        line = []
        for name, rated, r in robots:
            h = r.data.root_pos_w[0, 2].item()
            tq = r.data.applied_torque.abs().max().item()
            fallen = h < 0.08 or r.data.projected_gravity_b[0, 2].item() > -0.7
            extra = f" {tq / rated * 100:3.0f}%rated" if rated else ""
            line.append(f"{name}: h={h:.3f} tau={tq:.2f}{extra}{' FALLEN' if fallen else ''}")
        print(f"t={t:4.1f}s | " + " | ".join(line))
print("최대 토크(N·m):", {n: round(v, 2) for n, v in peaks.items()})
app.close()
