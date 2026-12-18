"""PhysX free-base preview of original Yertle foot waveform, current capped assets."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from isaaclab.app import AppLauncher
from yertle_isaac_ik import Geometry, Adapter, LEGS
from yertle_operator import OperatorGait, MAX_HEIGHT, MAX_TILT

ROOT=Path(__file__).resolve().parents[2]
ROBOTS=("baekgu","hwanggu","heukgu")
DT=.005
p=argparse.ArgumentParser(description=__doc__)
p.add_argument("--assets",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--seconds",type=int,default=15)
p.add_argument("--view",choices=["front","side","diagonal"],default="front")
p.add_argument("--control",choices=["auto","keyboard","ros"],default="auto")
p.add_argument("--ipc-dir",type=Path)
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
out=a.out.resolve()
paths={n:(a.assets/n/(n+".usd")).resolve() for n in ROBOTS}
if out.exists() or ROOT==out or ROOT in out.parents or not all(x.is_file() for x in paths.values()) or not 5<=a.seconds<=(90 if a.control!="auto" else 30) or (a.headless and a.control=="keyboard"):
    p.error("New external output, colored USDs, auto 5-30s or GUI keyboard 5-90s required")
if a.control=="ros":
    from trio_ros_ipc import isolated
    isolated()
    if a.ipc_dir is None: p.error("ROS mode requires private IPC directory")
elif a.ipc_dir is not None: p.error("--ipc-dir only for ROS mode")
geo=Geometry()
out.mkdir(parents=True)
app=AppLauncher(a).app
import torch
import isaaclab.sim as su
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
sys.path.insert(0,str(ROOT))
from isaac_lab.yertle_cfg import YERTLE_CFG
if a.control=="ros":
    from trio_isaac_ros import SimIPC, enable, graph
ros_ipc=None

def angles(q):
    w,x,y,z=q
    return (math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
            math.degrees(math.asin(max(-1.,min(1.,2*(w*y-z*x))))),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def digest(path): return hashlib.sha256(path.read_bytes()).hexdigest()

def run():
    global ros_ipc
    if a.control=="ros": enable(app)
    sim_cfg=su.SimulationCfg(dt=DT,device=a.device)
    sim_cfg.physx.enable_external_forces_every_iteration=True
    sim=su.SimulationContext(sim_cfg)
    eye={"front":[3.0,0.,1.15],"side":[.8,3.2,1.25],"diagonal":[2.3,2.3,1.45]}[a.view]
    sim.set_camera_view(eye,[.45,0,.18])
    ground=su.GroundPlaneCfg(physics_material=su.RigidBodyMaterialCfg(static_friction=.9,dynamic_friction=.9))
    ground.func("/World/Ground",ground)
    light=su.DomeLightCfg(intensity=2000.)
    light.func("/World/Light",light)
    robots={}; sensors={}; controllers={}; meta={}
    neutral={leg+"_"+j:v for leg in LEGS for j,v in zip(("shoulder","thigh","shin"),geo.neutral)}
    for i,n in enumerate(ROBOTS):
        cfg=YERTLE_CFG.replace(prim_path=f"/World/{n}")
        cfg.spawn.usd_path=str(paths[n])
        cfg.init_state.pos=(0.,(i-1)*.7,geo.spawn_z)
        cfg.init_state.joint_pos=neutral.copy()
        cfg.spawn.articulation_props.fix_root_link=False
        cfg.spawn.articulation_props.solver_position_iteration_count=8
        cfg.spawn.articulation_props.solver_velocity_iteration_count=2
        cfg.actuators["legs"]=ImplicitActuatorCfg(joint_names_expr=[".*_shoulder",".*_thigh",".*_shin"],
             stiffness=25.,damping=.5,effort_limit_sim=3.,velocity_limit_sim=10.)
        robots[n]=Articulation(cfg)
        sensors[n]=ContactSensor(ContactSensorCfg(prim_path=f"/World/{n}/.*",update_period=0.,history_length=0))
        controllers[n]=OperatorGait(geo) if a.control!="auto" else Adapter(geo)
    if a.control=="ros":
        graph()
        ros_ipc=SimIPC(a.ipc_dir)
    sim.reset()
    for n,r in robots.items():
        names=list(r.joint_names); bodies=list(sensors[n].body_names)
        if r.is_fixed_base or set(names)!=set(neutral) or len(names)!=12 or set(bodies)!=set(r.body_names):
            raise RuntimeError(n+": unexpected articulation/contact mapping")
        lo,hi=r.data.joint_pos_limits[...,0],r.data.joint_pos_limits[...,1]
        for j,name in enumerate(names):
            if abs(float(lo[0,j])-geo.limits[name][0])>.01 or abs(float(hi[0,j])-geo.limits[name][1])>.01:
                raise RuntimeError(n+": USD limits differ from protected URDF: "+name)
        q0=r.data.default_joint_pos.clone()
        root=r.data.default_root_state.clone()
        r.write_root_pose_to_sim(root[:,:7])
        r.write_root_velocity_to_sim(torch.zeros_like(root[:,7:]))
        r.write_joint_state_to_sim(q0,torch.zeros_like(q0))
        r.reset(); sensors[n].reset()
        meta[n]={"names":names,"lo":lo,"hi":hi,"q":q0,"goal":q0.clone(),
                 "feet":{leg:bodies.index(leg+"_shin") for leg in LEGS},
                 "other":[i for i,b in enumerate(bodies) if not b.endswith("_shin")]}
    operator={"selected":ROBOTS,"speed":1.,"pose":[0.,0.,0.]}
    keyboard=None
    if a.control=="keyboard":
        from isaaclab.devices import Se2Keyboard, Se2KeyboardCfg
        keyboard=Se2Keyboard(Se2KeyboardCfg(v_x_sensitivity=1.,v_y_sensitivity=1.,omega_z_sensitivity=1.))
        keyboard.reset()
        def select(names):
            operator["selected"]=names
            operator["pose"]=[0.,0.,0.]
            keyboard.reset()
            print("SELECT",names,flush=True)
        def adjust(index,delta,limit):
            operator["pose"][index]=max(-limit,min(limit,operator["pose"][index]+delta))
            print("POSE",operator["pose"],flush=True)
        def change_speed(delta):
            operator["speed"]=max(.25,min(1.,operator["speed"]+delta))
            print("STRIDE_SCALE",operator["speed"],flush=True)
        def neutralize():
            keyboard.reset()
            operator["pose"]=[0.,0.,0.]
        for key,names in (("B",("baekgu",)),("H",("hwanggu",)),("K",("heukgu",)),("G",ROBOTS)):
            keyboard.add_callback(key,lambda names=names:select(names))
        keyboard.add_callback("M",lambda:change_speed(.25))
        keyboard.add_callback("N",lambda:change_speed(-.25))
        keyboard.add_callback("Q",lambda:adjust(0,.004,MAX_HEIGHT))
        keyboard.add_callback("E",lambda:adjust(0,-.004,MAX_HEIGHT))
        keyboard.add_callback("T",lambda:adjust(1,math.radians(1),MAX_TILT))
        keyboard.add_callback("Y",lambda:adjust(1,-math.radians(1),MAX_TILT))
        keyboard.add_callback("U",lambda:adjust(2,math.radians(1),MAX_TILT))
        keyboard.add_callback("I",lambda:adjust(2,-math.radians(1),MAX_TILT))
        keyboard.add_callback("P",neutralize)
        print(keyboard,flush=True)
        print("B/H/K/G select; M/N stride; Q/E height; T/Y roll; U/I pitch; P neutral",flush=True)
    commands={n:[0.,0.,0.] for n in ROBOTS}
    poses={n:[0.,0.,0.] for n in ROBOTS}
    command_counts={n:dict(forward=0,backward=0,lateral=0,turn=0,stop=0) for n in ROBOTS}
    data={n:dict(samples=0,min_height_m=geo.spawn_z,max_abs_joint_velocity_rad_s=0.,max_tilt_deg=0.,
                 shin_touchdowns=dict.fromkeys(LEGS,0),nonshin_contact_samples=0,forward_m=None,
                 max_pd_proxy_Nm=0.,joint_accel_sum=0.) for n in ROBOTS}
    previous={n:set() for n in ROBOTS}; prev_v={}; start={}; late_start={}
    prev_xy={}; heading_start={}; heading_sum={n:0. for n in ROBOTS}; heading_abs={n:0. for n in ROBOTS}; backward={n:0. for n in ROBOTS}
    stop=None; count=0; wall=time.monotonic()
    steps=round(a.seconds/DT)
    with (out/"trace.csv").open("x",newline="") as f:
        w=csv.writer(f)
        w.writerow(["step","time_s","robot","x_m","y_m","z_m","roll_deg","pitch_deg","max_joint_velocity_rad_s",
                    "shin_contacts","nonshin_contact","joint_accel_rms_rad_s2","pd_proxy_peak_Nm",
                    "targets_rad_json","joint_pos_rad_json","yaw_deg","body_forward_delta_m","body_forward_total_m","normalized_motion_json","requested_pose_json"])
        for step in range(steps):
            if not app.is_running(): stop="window_closed"; break
            t=step*DT
            # One-second settling, then one-second smooth amplitude ramp.
            u=max(0.,min(1.,t-1.))
            amp=u*u*(3.-2.*u)
            if step%4==0:
                requested=keyboard.advance().tolist() if keyboard is not None and t>=1. else [0.,0.,0.]
                ros_requests=ros_ipc.tick(enabled=t>=1.) if ros_ipc is not None else None
                for n,r in robots.items():
                    m=meta[n]; roll,pitch,_=angles(r.data.root_quat_w[0].tolist())
                    try:
                        if a.control=="auto":
                            vals=controllers[n].targets(max(0.,t-1.)*.7*360,amp,roll,pitch)
                        else:
                            selected=n in operator["selected"]
                            commands[n]=ros_requests[n] if ros_requests is not None else ([float(v)*operator["speed"] for v in requested] if selected else [0.,0.,0.])
                            poses[n]=[0.,0.,0.] if ros_requests is not None else (operator["pose"].copy() if selected else [0.,0.,0.])
                            vals=controllers[n].tick(commands[n],poses[n],roll,pitch)
                            vx,vy,wz=commands[n]
                            kind="stop" if max(abs(vx),abs(vy),abs(wz))<1e-6 else ("forward" if vx>0 else "backward") if abs(vx)>=max(abs(vy),abs(wz)) else "lateral" if abs(vy)>=abs(wz) else "turn"
                            command_counts[n][kind]+=1
                    except ValueError as e:
                        stop=n+": "+str(e); break
                    m["goal"]=torch.tensor([[vals[j] for j in m["names"]]],device=r.device)
                if stop: break
            for n,r in robots.items():
                m=meta[n]
                # Bounded target slew is not an increase to actual joint limits.
                m["q"]=m["q"]+(m["goal"]-m["q"]).clamp(-4.*DT,4.*DT)
                r.set_joint_position_target(m["q"])
                r.write_data_to_sim()
            sim.step(render=(step%4==0 and (not a.headless or ros_ipc is not None)))
            count=step+1
            positions={}
            for n,r in robots.items():
                r.update(DT); sensors[n].update(DT)
                m=meta[n]; d=data[n]
                q,v=r.data.joint_pos,r.data.joint_vel
                root=r.data.root_state_w[0]
                force=sensors[n].data.net_forces_w
                if not all(torch.isfinite(x).all().item() for x in (q,v,root,force)):
                    stop=n+":nonfinite"; continue
                x,y,z=root[:3].tolist()
                positions[n]=(x,y)
                roll,pitch,yaw=angles(root[3:7].tolist())
                speed=float(v.abs().max())
                acc=0. if n not in prev_v else float(((v-prev_v[n])/DT).square().mean().sqrt())
                prev_v[n]=v.clone()
                normal=force[0].norm(dim=-1)
                contact={leg for leg,j in m["feet"].items() if float(normal[j])>=1.}
                nonshin=any(float(normal[j])>=1. for j in m["other"])
                if t>=2.:
                    for leg in contact-previous[n]: d["shin_touchdowns"][leg]+=1
                previous[n]=contact
                proxy=float((25.*(m["q"]-q)-.5*v).abs().max())
                d["samples"]+=1; d["min_height_m"]=min(d["min_height_m"],z)
                d["max_abs_joint_velocity_rad_s"]=max(d["max_abs_joint_velocity_rad_s"],speed)
                d["max_tilt_deg"]=max(d["max_tilt_deg"],abs(roll),abs(pitch))
                d["max_pd_proxy_Nm"]=max(d["max_pd_proxy_Nm"],proxy)
                d["joint_accel_sum"]+=acc*acc
                d["nonshin_contact_samples"]+=int(nonshin)
                body_delta=0.
                if t>=2.:
                    if n not in start:
                        start[n]=(x,y)
                        heading_start[n]=yaw
                    elif n in prev_xy:
                        px,py,pyaw=prev_xy[n]
                        mid=pyaw+.5*math.atan2(math.sin(yaw-pyaw),math.cos(yaw-pyaw))
                        body_delta=(x-px)*math.cos(mid)+(y-py)*math.sin(mid)
                        heading_sum[n]+=body_delta
                        heading_abs[n]+=abs(body_delta)
                        backward[n]+=max(0.,-body_delta)
                    d["forward_m"]=x-start[n][0]; d["lateral_m"]=y-start[n][1]
                    d["body_forward_m"]=heading_sum[n]
                    d["body_backward_path_m"]=backward[n]
                    d["body_forward_path_fraction"]=1.-backward[n]/heading_abs[n] if heading_abs[n]>1e-9 else None
                    d["max_abs_yaw_from_start_deg"]=max(d.get("max_abs_yaw_from_start_deg",0.),abs(math.degrees(math.atan2(math.sin(yaw-heading_start[n]),math.cos(yaw-heading_start[n])))))
                prev_xy[n]=(x,y,yaw)
                if t>=a.seconds/2 and n not in late_start: late_start[n]=x
                if n in late_start: d["late_forward_m"]=x-late_start[n]
                w.writerow([count,count*DT,n,x,y,z,roll,pitch,speed,len(contact),int(nonshin),acc,proxy,
                            json.dumps(dict(zip(m["names"],m["q"][0].tolist()))),json.dumps(dict(zip(m["names"],q[0].tolist()))),math.degrees(yaw),body_delta,heading_sum[n],json.dumps(commands[n] if a.control!="auto" else [amp,0.,0.]),json.dumps(poses[n])])
                if z<.12 or abs(roll)>45 or abs(pitch)>45 or nonshin:
                    stop=stop or n+":fall_or_nonshin_contact"
                if ((q<m["lo"]-.02)|(q>m["hi"]+.02)).any().item(): stop=stop or n+":joint_limit"
            if any(math.dist(positions[n],positions[k])<.35 for i,n in enumerate(ROBOTS) for k in ROBOTS[i+1:] if n in positions and k in positions):
                stop=stop or "inter_robot_separation"
            if ros_ipc is not None and count%8==0 and not stop:
                ros_ipc.telemetry(robots,controllers,commands,count*DT)
            if count%200==0:
                f.flush()
                print("ISAAC_ORIGINAL",count*DT,{n:round(d["forward_m"] or 0.,3) for n,d in data.items()},flush=True)
            if stop: break
            if not a.headless or ros_ipc is not None: time.sleep(max(0.,wall+count*DT-time.monotonic()))
    for n,d in data.items():
        d["joint_accel_rms_rad_s2"]=math.sqrt(d.pop("joint_accel_sum")/max(1,d["samples"]-1))
        d["command_ticks"]=command_counts[n] if a.control!="auto" else None
        d["screen_pass"]=bool(not stop and count==steps and d["samples"]==steps and
            d["max_abs_joint_velocity_rad_s"]<=10.1 and d["max_tilt_deg"]<=25 and
            d["nonshin_contact_samples"]==0 and d["forward_m"] is not None and d["forward_m"]>=.03*(a.seconds-2) and
            d.get("late_forward_m",0.)>=.03*a.seconds/2 and min(d["shin_touchdowns"].values())>=2 and
            d.get("body_forward_m",0.)>=.03*(a.seconds-2))
        if a.control!="auto":
            # Interactive smoke measures bounded execution, not directional qualification.
            d["screen_pass"]=bool(not stop and count==steps and d["samples"]==steps and
                d["max_abs_joint_velocity_rad_s"]<=10.1 and d["max_tilt_deg"]<=25 and d["nonshin_contact_samples"]==0)
    summary={"status":"PASS" if all(d["screen_pass"] for d in data.values()) and (a.control=="auto" or any(sum(v for k,v in counts.items() if k!="stop") for counts in command_counts.values())) else "FAIL",
             "scope":"exploratory Isaac Sim original waveform with current URDF IK; not formal qualification",
             "stop":stop,"steps":count,"expected_steps":steps,"dt":DT,"spawn_height_m":geo.spawn_z,
             "camera_view":a.view,"control":a.control,"screen_type":"ros_physics_smoke_not_dds_validation" if ros_ipc is not None else ("interactive_bounded_smoke_not_direction_validation" if keyboard is not None else "forward_preview"),"ipc_state_packets_sent":ros_ipc.sent if ros_ipc is not None else None, "heading_convention":"URDF front shoulders at positive local X; body_forward_m integrates planar displacement projected onto mid-step yaw",
             "effort_limit_sim_Nm":3.,"velocity_limit_sim_rad_s":10.,"pd_proxy_not_actual_torque":True,
             "assets":{n:{str(f.relative_to(path.parent)):digest(f) for f in sorted(path.parent.rglob("*")) if f.is_file()} for n,path in paths.items()},
             "robots":data,"formal_status":"NOT_VERIFIED","purchase":"HOLD"}
    tmp=out/"summary.tmp"; tmp.write_text(json.dumps(summary,indent=2,allow_nan=False)); tmp.replace(out/"summary.json")
    print(json.dumps(summary,indent=2),flush=True)
    return summary["status"]=="PASS"

if __name__=="__main__":
    try: ok=run()
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stderr.flush()
        print("PREVIEW_RUNTIME_ERROR; see traceback above",flush=True)
        ok=False
    finally:
        if ros_ipc is not None: ros_ipc.close()
        context=su.SimulationContext.instance()
        if context is not None and hasattr(context,"_disable_app_control_on_stop_handle"):
            context._disable_app_control_on_stop_handle=True
        app.set_setting("/app/fastShutdown",True)
        app.close(wait_for_replicator=False,skip_cleanup=False)
    raise SystemExit(0 if ok else 1)
