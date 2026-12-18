"""Simulation-only repeated stance, support and experimental gait tests.
Contact is measured at rigid-link level (shin includes foot); no self-contact
coverage is claimed. Uses the previously tested actuator settings.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

from isaaclab.app import AppLauncher

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--usd", type=Path, required=True)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--mode", choices=["repeat","balance","gait"], required=True)
p.add_argument("--gait", choices=["crawl","trot"], default="crawl")
p.add_argument("--command", choices=["forward","backward","left","right","stop"], default="forward")
p.add_argument("--trials", type=int, default=10)
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
ROOT=Path(__file__).resolve().parents[2]
usd=a.usd.expanduser().resolve()
out=a.out.expanduser().resolve()
if not usd.is_file() or usd.suffix!=".usd" or out.exists() or ROOT in out.parents or out==ROOT:
    p.error("Need existing USD and new external output directory")
if not 1<=a.trials<=10:
    p.error("trials must be 1..10")
out.mkdir(parents=True)
launcher=AppLauncher(a)
app=launcher.app

import torch
import isaaclab.sim as su
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
sys.path.insert(0,str(ROOT/"isaac_lab"))
from yertle_cfg import YERTLE_CFG
sys.path.insert(0,str(ROOT/"baekgu"/"control"))
from experimental_gait import LEGS, offsets, smooth

DT=1/120
FORCE=1.0 # provisional contact threshold, N
EXPECTED={f"{l}_{j}" for l in LEGS for j in ("shoulder","thigh","shin")}
FOOT={l:f"{l}_shin" for l in LEGS}
def euler(q):
    w,x,y,z=q
    return (math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
            math.degrees(math.asin(max(-1.,min(1.,2*(w*y-z*x))))),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def run():
    sim=su.SimulationContext(su.SimulationCfg(dt=DT,device=a.device))
    sim.set_camera_view([.7,.7,.55],[0,0,.23])
    g=su.GroundPlaneCfg()
    g.func("/World/Ground",g)
    light=su.DomeLightCfg(intensity=2000.)
    light.func("/World/Light",light)
    cfg=YERTLE_CFG.replace(prim_path="/World/BAEKGU")
    cfg.spawn.usd_path=str(usd)
    cfg.spawn.articulation_props.fix_root_link=False
    cfg.spawn.activate_contact_sensors=True
    cfg.actuators["legs"]=ImplicitActuatorCfg(joint_names_expr=[".*_shoulder",".*_thigh",".*_shin"],
        effort_limit_sim=3.,velocity_limit_sim=10.,stiffness=25.,damping=.5)
    robot=Articulation(cfg)
    sensor=ContactSensor(ContactSensorCfg(prim_path="/World/BAEKGU/.*",
        update_period=0.,history_length=0))
    sim.reset()
    names=list(robot.joint_names)
    bodies=list(sensor.body_names)
    if len(names)!=12 or set(names)!=EXPECTED or robot.is_fixed_base:
        raise RuntimeError("Joint or free-base mismatch")
    if set(bodies)!=set(robot.body_names) or not set(FOOT.values()).issubset(bodies):
        raise RuntimeError(f"Incomplete contact mapping: {bodies}; robot={robot.body_names}")
    print("CONTACT_BODIES",bodies,flush=True)
    foot_idx={l:bodies.index(b) for l,b in FOOT.items()}
    other=[i for i,b in enumerate(bodies) if b not in FOOT.values()]
    if not other:
        raise RuntimeError("No non-shin contact channels")
    q0=robot.data.default_joint_pos.clone()
    lo,hi=robot.data.joint_pos_limits[...,0],robot.data.joint_pos_limits[...,1]
    if not ((q0>lo)&(q0<hi)).all().item():
        raise RuntimeError("Bad nominal stance")
    root0=robot.data.default_root_state.clone()
    results=[]
    cases=list(range(1,a.trials+1)) if a.mode=="repeat" else list(LEGS) if a.mode=="balance" else [a.command]
    for case in cases:
        robot.write_root_pose_to_sim(root0[:,:7])
        robot.write_root_velocity_to_sim(torch.zeros_like(root0[:,7:]))
        robot.write_joint_state_to_sim(q0,torch.zeros_like(q0))
        robot.reset()
        sensor.reset()
        rows=[]
        stop=None
        # repeat: 30 simulated seconds, including initial settling.
        # balance: settle, ramp, lift hold, lower, recover.
        # gait: settle, walk with ramp, recover.
        seconds=30 if a.mode=="repeat" else 7 if a.mode=="balance" else 15
        fname=out/f"{a.mode}_{case}.csv"
        with fname.open("x",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(["time_s","phase","x_m","y_m","height_m","roll_deg","pitch_deg","yaw_rad",
                *[b+"_normal_N" for b in bodies],*[n+"_rad" for n in names],*[n+"_target_rad" for n in names]])
            for i in range(round(seconds/DT)):
                if not app.is_running():
                    raise RuntimeError("App closed; incomplete run")
                t=i*DT
                target=q0.clone()
                phase="stand"
                if a.mode=="balance":
                    phase="settle" if t<2 else "lift" if t<5 else "recover"
                    gain=smooth(t-2)*smooth(5-t)
                    target[0,names.index(f"{case}_thigh")]-=.09*gain
                    target[0,names.index(f"{case}_shin")]+=.18*gain
                elif a.mode=="gait":
                    phase="settle" if t<2 else "walk" if t<12 else "recover"
                    gain=smooth(t-2)*smooth(12-t)
                    delta,_=offsets(a.gait,a.command,max(0.,t-2),gain)
                    for j,n in enumerate(names):
                        target[0,j]+=delta[n]
                if not ((target>lo)&(target<hi)).all().item():
                    raise RuntimeError("Target outside hard limits")
                robot.set_joint_position_target(target)
                robot.write_data_to_sim()
                sim.step()
                robot.update(DT)
                sensor.update(DT)
                q=robot.data.joint_pos
                state=robot.data.root_state_w[0]
                forces=sensor.data.net_forces_w
                if tuple(forces.shape)!=(1,len(bodies),3):
                    raise RuntimeError(f"Unexpected contact shape {forces.shape}")
                if not (torch.isfinite(q).all() & torch.isfinite(state).all() & torch.isfinite(forces).all()).item():
                    stop="nonfinite"
                    break
                mags=forces[0].norm(dim=-1).tolist()
                x,y,z=state[:3].tolist()
                roll,pitch,yaw=euler(state[3:7].tolist())
                active={l for l,j in foot_idx.items() if mags[j]>=FORCE}
                nonfoot=max(mags[j] for j in other)>=FORCE
                violation=bool(((q<lo-.02)|(q>hi+.02)).any().item())
                rows.append((t+DT,x,y,z,roll,pitch,yaw,active,nonfoot))
                writer.writerow([t+DT,phase,x,y,z,roll,pitch,yaw,*mags,*q[0].tolist(),*target[0].tolist()])
                if violation or nonfoot or z<.12 or abs(roll)>45 or abs(pitch)>45:
                    stop="joint_limit" if violation else "non_shin_contact" if nonfoot else "fall_threshold"
                    break
        if not rows:
            raise RuntimeError("No valid samples")
        rms=lambda k:math.sqrt(sum(r[k]**2 for r in rows)/len(rows))
        tail=rows[-120:]
        drift=max(r[3] for r in tail)-min(r[3] for r in tail)
        settled=[r for r in rows if r[0]>=2.]
        support4=sum(len(r[7])==4 for r in settled)/max(1,len(settled))
        result={"case":case,"samples":len(rows),"sim_s":rows[-1][0],
            "roll_rms_deg":rms(4),"pitch_rms_deg":rms(5),"min_height_m":min(r[3] for r in rows),
            "final_height_m":rows[-1][3],"final_1s_range_m":drift,"four_support_fraction_after_2s":support4,
            "non_shin_contact_samples":sum(r[8] for r in rows),"stop_reason":stop,
            "csv_sha256":hashlib.sha256(fname.read_bytes()).hexdigest()}
        ok=stop is None and len(rows)==round(seconds/DT)
        if a.mode=="repeat":
            ok &= rms(4)<=5 and rms(5)<=5 and drift<=.02 and support4>=.95
        elif a.mode=="balance":
            held=[r for r in rows if 3.1<=r[0]<=3.9]
            ratio=sum(case not in r[7] and set(LEGS)-{case}<=r[7] for r in held)/max(1,len(held))
            recovered=sum(len(r[7])==4 for r in tail)/len(tail)
            result.update(three_support_fraction=ratio,recovered_four_support_fraction=recovered)
            ok &= bool(held) and ratio>=.8 and recovered>=.95 and rms(4)<=10 and rms(5)<=10
        else:
            start=min(rows,key=lambda r:abs(r[0]-2))
            end=rows[-1]
            dx,dy=end[1]-start[1],end[2]-start[2]
            forward=dx*math.cos(start[6])+dy*math.sin(start[6])
            yaw=math.atan2(math.sin(end[6]-start[6]),math.cos(end[6]-start[6]))
            recovered=sum(len(r[7])==4 for r in tail)/len(tail)
            result.update(forward_displacement_m=forward,yaw_change_rad=yaw,
                          planar_displacement_m=math.hypot(dx,dy),recovered_four_support_fraction=recovered)
            desired={"forward":forward>=.03,"backward":forward<=-.03,"left":yaw>=.1,
                     "right":yaw<=-.1,"stop":math.hypot(dx,dy)<=.03 and abs(yaw)<=.1}[a.command]
            ok &= desired and recovered>=.95 and rms(4)<=10 and rms(5)<=10
        result["status"]="PASS" if ok else "FAIL"
        results.append(result)
        print("CASE",json.dumps(result),flush=True)
        (out/"summary.json").write_text(json.dumps({"mode":a.mode,"gait":a.gait,"command":a.command,
            "usd_sha256":hashlib.sha256(usd.read_bytes()).hexdigest(),"contact_threshold_N":FORCE,
            "contact_scope":"all reported rigid links; no self collisions; shin includes foot",
            "completed_cases":len(results),"expected_cases":len(cases),"results":results,
            "full_g01":"NOT_RUN"},indent=2))
    total=sum(r["status"]=="PASS" for r in results)
    print(f"{a.mode.upper()}_DIAGNOSTIC {total}/{len(cases)} PASS; FULL_G01=NOT_RUN",flush=True)
    if total!=len(cases):
        raise SystemExit(1)

if __name__=="__main__":
    try:
        run()
    finally:
        app.close()
