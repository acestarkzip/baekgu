"""G01 diagnostic only: fixed-base joint sweep or free-base standing.
Run through Isaac Lab 2.3.2's launcher; no hardware communication.
A partial smoke result is not a complete G01 pass.
"""
import argparse
import csv
import math
from pathlib import Path
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--usd", type=Path, required=True)
parser.add_argument("--log", type=Path, required=True)
parser.add_argument("--mode", choices=["joints", "stand"], default="joints")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
ROOT = Path(__file__).resolve().parents[2]
usd = args.usd.expanduser().resolve()
log = args.log.expanduser().resolve()
if not usd.is_file() or usd.suffix != ".usd":
    parser.error("USD file not found")
if ROOT in log.parents or log.exists():
    parser.error("Use a new CSV log outside the repository")
launcher = AppLauncher(args)
app = launcher.app

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg

sys.path.insert(0, str(ROOT / "isaac_lab"))
from yertle_cfg import YERTLE_CFG

DT = 1 / 120
EXPECTED = {f"{leg}_{joint}" for leg in ("lf", "rf", "lb", "rb")
            for joint in ("shoulder", "thigh", "shin")}


def run():
    fixed = args.mode == "joints"
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=DT, device=args.device))
    sim.set_camera_view([0.7, 0.7, 0.55], [0, 0, 0.23])
    ground = sim_utils.GroundPlaneCfg()
    ground.func("/World/Ground", ground)
    light = sim_utils.DomeLightCfg(intensity=2000.0)
    light.func("/World/Light", light)
    cfg = YERTLE_CFG.replace(prim_path="/World/BAEKGU")
    cfg.spawn.usd_path = str(usd)
    cfg.spawn.articulation_props.fix_root_link = fixed
    cfg.init_state.pos = (0., 0., 0.45 if fixed else 0.25)
    cfg.actuators["legs"] = ImplicitActuatorCfg(
        joint_names_expr=[".*_shoulder", ".*_thigh", ".*_shin"],
        effort_limit_sim=3.0, velocity_limit_sim=10.0,
        stiffness=25.0, damping=0.5,
    )
    robot = Articulation(cfg)
    sim.reset()
    if set(robot.joint_names) != EXPECTED or len(robot.joint_names) != 12:
        raise RuntimeError(f"Unexpected joints: {robot.joint_names}")
    if robot.is_fixed_base != fixed:
        raise RuntimeError("Fixed/free base mismatch")
    print("JOINT_NAMES", robot.joint_names, flush=True)
    q0 = robot.data.default_joint_pos.clone()
    limits = robot.data.joint_pos_limits
    lower, upper = limits[..., 0], limits[..., 1]
    if not torch.all((q0 > lower) & (q0 < upper)).item():
        raise RuntimeError("Initial pose outside joint limits")
    if not fixed:
        root = robot.data.default_root_state.clone()
        robot.write_root_pose_to_sim(root[:, :7])
        robot.write_root_velocity_to_sim(root[:, 7:])
    robot.write_joint_state_to_sim(q0, torch.zeros_like(q0))
    robot.reset()
    log.parent.mkdir(parents=True, exist_ok=True)
    step = 0
    roll2, pitch2, heights = [], [], []
    errors = []
    with log.open("x", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time_s", "phase", "height_m", "roll_deg", "pitch_deg",
                         *[f"{n}_rad" for n in robot.joint_names],
                         *[f"{n}_target_rad" for n in robot.joint_names]])
        def hold(target, seconds, phase):
            nonlocal step
            for _ in range(round(seconds / DT)):
                if not app.is_running():
                    raise RuntimeError("Simulation closed before test completion")
                robot.set_joint_position_target(target)
                robot.write_data_to_sim()
                sim.step()
                robot.update(DT)
                step += 1
                q = robot.data.joint_pos
                state = robot.data.root_state_w[0]
                if not (torch.isfinite(q).all() & torch.isfinite(state).all()).item():
                    raise RuntimeError("Non-finite simulation state")
                if torch.any((q < lower - 0.02) | (q > upper + 0.02)).item():
                    raise RuntimeError("Joint limit exceeded by >0.02 rad")
                z = float(state[2].item())
                w, x, y, zz = state[3:7].tolist()
                roll = math.degrees(math.atan2(2*(w*x+y*zz), 1-2*(x*x+y*y)))
                pitch = math.degrees(math.asin(max(-1., min(1., 2*(w*y-zz*x)))))
                writer.writerow([step*DT, phase, z, roll, pitch,
                                 *q[0].tolist(), *target[0].tolist()])
                if not fixed:
                    roll2.append(roll*roll)
                    pitch2.append(pitch*pitch)
                    heights.append(z)
                    if z < 0.12 or abs(roll) > 45 or abs(pitch) > 45:
                        handle.flush()
                        raise RuntimeError("Standing failure: height/tilt stop threshold")
            handle.flush()
        if fixed:
            hold(q0, 1.0, "settle")
            for i, name in enumerate(robot.joint_names):
                hold(q0, 0.5, "neutral")
                before = float(robot.data.joint_pos[0, i].item())
                target = q0.clone()
                target[0, i] += 0.10
                if not (lower[0, i] < target[0, i] < upper[0, i]).item():
                    raise RuntimeError(f"Test target exceeds limits: {name}")
                hold(target, 1.0, name)
                after = float(robot.data.joint_pos[0, i].item())
                error = abs(after - float(target[0, i].item()))
                ok = after - before >= 0.04 and error <= 0.05
                errors.append(ok)
                print(f"JOINT {name}: delta={after-before:.4f} rad error={error:.4f} rad {'PASS' if ok else 'FAIL'}", flush=True)
            hold(q0, 1.0, "neutral")
            print(f"JOINT_SMOKE {'PASS' if all(errors) else 'FAIL'} {sum(errors)}/12", flush=True)
            if not all(errors):
                raise RuntimeError("Joint tracking smoke failed")
        else:
            hold(q0, 30.0, "stand")
            roll_rms = math.sqrt(sum(roll2)/len(roll2))
            pitch_rms = math.sqrt(sum(pitch2)/len(pitch2))
            drift = max(heights[-120:])-min(heights[-120:])
            print(f"STAND_SMOKE roll_rms_deg={roll_rms:.3f} pitch_rms_deg={pitch_rms:.3f} min_height_m={min(heights):.4f} final_height_m={heights[-1]:.4f} final_1s_range_m={drift:.4f}", flush=True)
            if roll_rms > 5 or pitch_rms > 5 or drift > 0.02:
                raise RuntimeError("Standing diagnostic threshold failed")
            print("STAND_SMOKE PASS (1 trial only; contacts NOT_RUN)", flush=True)
    print(f"CSV {log}; FULL_G01=NOT_RUN", flush=True)


if __name__ == "__main__":
    try:
        run()
    except Exception:
        print("DIAGNOSTIC_FAIL_OR_INCOMPLETE; FULL_G01=NOT_RUN", flush=True)
        raise
    finally:
        app.close()
