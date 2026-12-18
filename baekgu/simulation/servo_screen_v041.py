"""Sim-only v0.4 screening: implicit rectangular caps or separate explicit experiment.
One process per profile/mode; no CAD/URDF/firmware changes.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
from collections import deque
from isaaclab.app import AppLauncher
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"baekgu"/"hardware"))
from servo_profiles_v03 import P, JOINTS, cap
p=argparse.ArgumentParser(description=__doc__)
p.add_argument("--usd",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--motor",choices=P,required=True)
p.add_argument("--scenario",choices=["peak","derated20","rated"],default="peak")
p.add_argument("--mode",choices=["joints","stand"],default="stand")
p.add_argument("--ratio",type=float,default=1.,help="Hypothetical motor output speed / joint speed")
p.add_argument("--delay-ms",type=float,default=0.,help="Hypothetical command latency")
p.add_argument("--controller",choices=["implicit","explicit"],default="implicit")
p.add_argument("--kp",type=float,default=2.)
p.add_argument("--kd",type=float,default=.02)
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
usd=a.usd.expanduser().resolve()
out=a.out.expanduser().resolve()
spec=P[a.motor]
limit=cap(spec,a.scenario)
if not usd.is_file() or out.exists() or out==ROOT or ROOT in out.parents:
    p.error("Existing USD and new external output directory required")
if limit is None or not .5<=a.ratio<=2 or not 0<=a.delay_ms<=100:
    p.error("Missing rated torque or unsupported sensitivity range")
out.mkdir(parents=True)
launcher=AppLauncher(a)
app=launcher.app
import torch
import isaaclab.sim as su
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg
sys.path.insert(0,str(ROOT/"isaac_lab"))
from yertle_cfg import YERTLE_CFG
DT=1/120 if a.controller=="implicit" else 1/1000
KP,KD=a.kp,a.kd
def run():
    fixed=a.mode=="joints"
    sim=su.SimulationContext(su.SimulationCfg(dt=DT,device=a.device))
    sim.set_camera_view([.7,.7,.55],[0,0,.23])
    g=su.GroundPlaneCfg()
    g.func("/World/Ground",g)
    l=su.DomeLightCfg(intensity=2000.)
    l.func("/World/Light",l)
    cfg=YERTLE_CFG.replace(prim_path="/World/BAEKGU")
    cfg.spawn.usd_path=str(usd)
    cfg.spawn.articulation_props.fix_root_link=fixed
    cfg.init_state.pos=(0.,0.,.45 if fixed else .25)
    # Preserve upstream implicit gains; explicit is a separate experimental path.
    cfg.actuators["legs"]=ImplicitActuatorCfg(joint_names_expr=[".*_shoulder",".*_thigh",".*_shin"],
        stiffness=25. if a.controller=="implicit" else 0.,damping=.5 if a.controller=="implicit" else 0.,effort_limit_sim=limit*a.ratio,
        velocity_limit_sim=spec["speed"]/a.ratio)
    if a.controller=="explicit":
        cfg.spawn.articulation_props.solver_velocity_iteration_count=2
    robot=Articulation(cfg)
    sim.reset()
    names=list(robot.joint_names)
    if set(names)!=set(JOINTS) or len(names)!=12 or robot.is_fixed_base!=fixed:
        raise RuntimeError("Unexpected articulation")
    q0=robot.data.default_joint_pos.clone()
    lo,hi=robot.data.joint_pos_limits[...,0],robot.data.joint_pos_limits[...,1]
    if not ((q0>lo)&(q0<hi)).all().item():
        raise RuntimeError("Invalid stance")
    if not fixed:
        root=robot.data.default_root_state.clone()
        robot.write_root_pose_to_sim(root[:,:7])
        robot.write_root_velocity_to_sim(torch.zeros_like(root[:,7:]))
    robot.write_joint_state_to_sim(q0,torch.zeros_like(q0))
    robot.reset()
    delay_steps=round(a.delay_ms/1000/DT)
    queue=deque([q0.clone() for _ in range(delay_steps+1)],maxlen=delay_steps+1)
    rms_sum=[0.,0.]
    min_z=float("inf")
    heights=[]
    sumerr=torch.zeros_like(q0)
    maxerr=torch.zeros_like(q0)
    maxtau=torch.zeros_like(q0)
    maxvel=torch.zeros_like(q0)
    saturation=torch.zeros_like(q0)
    joint_results=[]
    samples=0
    failure=None
    def step(target,phase,writer):
        nonlocal samples,min_z,failure
        if not app.is_running(): raise RuntimeError("Incomplete: app closed")
        if not ((target>lo)&(target<hi)).all().item(): raise RuntimeError("Target out of range")
        queue.append(target.clone())
        cmd=queue[0]
        q=robot.data.joint_pos
        v=robot.data.joint_vel
        demand=KP*(cmd-q)-KD*v
        if a.motor=="baseline":
            available=torch.full_like(v,limit*a.ratio)
        else:
            available=torch.minimum(torch.full_like(v,limit),
                spec["stall"]*torch.clamp(1.-v.abs()*a.ratio/spec["speed"],min=0.))*a.ratio
        tau=torch.clamp(demand,min=-available,max=available)
        if a.controller=="implicit":
            available=torch.full_like(v,limit*a.ratio)
            demand=25.*(cmd-q)-.5*v
            tau=torch.clamp(demand,min=-available,max=available)
            robot.set_joint_position_target(cmd)
        else:
            robot.set_joint_effort_target(tau)
        robot.write_data_to_sim()
        sim.step()
        robot.update(DT)
        q=robot.data.joint_pos
        v=robot.data.joint_vel
        state=robot.data.root_state_w[0]
        if not (torch.isfinite(q).all() & torch.isfinite(v).all() & torch.isfinite(state).all() & torch.isfinite(tau).all()).item():
            failure="nonfinite"
            return False
        z=float(state[2].item())
        w,x,y,zz=state[3:7].tolist()
        roll=math.degrees(math.atan2(2*(w*x+y*zz),1-2*(x*x+y*y)))
        pitch=math.degrees(math.asin(max(-1.,min(1.,2*(w*y-zz*x)))))
        samples+=1
        if samples % round(1/DT)==0:
            print(f"PROGRESS {a.motor} {phase} {samples*DT:.1f}s",flush=True)
        rms_sum[0]+=roll*roll
        rms_sum[1]+=pitch*pitch
        min_z=min(min_z,z)
        heights.append(z)
        err=(target-q).abs()
        sumerr.add_(err)
        maxerr.copy_(torch.maximum(maxerr,err))
        maxtau.copy_(torch.maximum(maxtau,tau.abs()))
        maxvel.copy_(torch.maximum(maxvel,v.abs()))
        saturation.add_((demand.abs()>available+1e-6).float())
        writer.writerow([samples*DT,phase,z,roll,pitch,*q[0].tolist(),*v[0].tolist(),
            *target[0].tolist(),*cmd[0].tolist(),*tau[0].tolist(),*available[0].tolist()])
        if ((q<lo-.02)|(q>hi+.02)).any().item():
            failure="joint_limit"
        elif not fixed and (z<.12 or abs(roll)>45 or abs(pitch)>45):
            failure="fall_threshold"
        return failure is None
    with (out/"trace.csv").open("x",newline="") as f:
        wr=csv.writer(f)
        wr.writerow(["time_s","phase","height_m","roll_deg","pitch_deg"]+
            [n+"_"+field for field in ("q_rad","v_rad_s","target_rad","delayed_target_rad","torque_command_Nm","available_proxy_Nm") for n in names])
        def hold(q,t,phase):
            for _ in range(round(t/DT)):
                if not step(q,phase,wr): return False
            return True
        if fixed:
            if hold(q0,1.,"settle"):
                for i,n in enumerate(names):
                    if not hold(q0,.5,"neutral"): break
                    before=float(robot.data.joint_pos[0,i])
                    target=q0.clone()
                    target[0,i]+=.1
                    if not hold(target,1.,n): break
                    actual=float(robot.data.joint_pos[0,i])
                    error=abs(actual-float(target[0,i]))
                    joint_results.append(dict(joint=n,delta_rad=actual-before,final_error_rad=error,
                        status="PASS" if actual-before>=.04 and error<=.05 else "FAIL"))
        else:
            hold(q0,30.,"stand")
    if not samples: raise RuntimeError("No valid sample")
    roll,pitch=(math.sqrt(s/samples) for s in rms_sum)
    drift=max(heights[-round(1/DT):])-min(heights[-120:])
    ok=failure is None and (len(joint_results)==12 and all(r["status"]=="PASS" for r in joint_results) if fixed else samples==round(30/DT) and roll<=5 and pitch<=5 and drift<=.02)
    if float(maxvel.max())>spec["speed"]/a.ratio+.1:
        ok=False
        failure=failure or "velocity_cap_exceeded"
    summary=dict(profile=a.motor,spec=spec,scenario=a.scenario,mode=a.mode,status="PASS" if ok else "FAIL",
        samples=samples,sim_seconds=samples*DT,failure=failure,roll_rms_deg=roll,pitch_rms_deg=pitch,
        min_height_m=min_z,final_height_m=heights[-1],final_1s_range_m=drift,
        ratio_assumed=a.ratio,delay_requested_ms=a.delay_ms,delay_realized_ms=delay_steps*DT*1000,
        controller=a.controller,dt=DT,kp=25. if a.controller=="implicit" else KP,kd=.5 if a.controller=="implicit" else KD,
        torque_model="rectangular solver caps; torque log is proxy" if a.controller=="implicit" else "experimental linear torque-speed proxy",
        mass_inertia="original USD unchanged; physical allocation unverified",
        travel="original URDF joint limits only; motor range mapping unverified",
        thermal="NOT_MODELED",contacts="NOT_RUN",full_g01="NOT_RUN",purchase="HOLD",
        usd_sha256=hashlib.sha256(usd.read_bytes()).hexdigest(),joint_results=joint_results,
        per_joint={n:dict(mean_tracking_error_rad=float(sumerr[0,i])/samples,max_tracking_error_rad=float(maxerr[0,i]),
            max_commanded_torque_Nm=float(maxtau[0,i]),max_abs_velocity_rad_s=float(maxvel[0,i]),
            saturation_fraction=float(saturation[0,i])/samples) for i,n in enumerate(names)})
    tmp=out/"summary.tmp"
    tmp.write_text(json.dumps(summary,indent=2)+"\n")
    tmp.replace(out/"summary.json")
    print("SERVO_SCREEN",a.motor,a.scenario,a.mode,summary["status"],flush=True)
    return ok
if __name__=="__main__":
    try:
        ok=run()
    finally:
        print("CLOSING_APP",flush=True)
        app.close()
        print("APP_CLOSE_RETURNED",flush=True)
    raise SystemExit(0 if ok else 1)
