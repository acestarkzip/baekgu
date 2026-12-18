"""Historical Yertle GUI controller reproduction in PyBullet; no hardware validation."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from generate_colors import generate, COLORS, ROOT
from original_yertle_gait import OriginalGait, NAMES, current_limits

ROBOTS=("baekgu","hwanggu","heukgu")
DT=1/240
CONTROL_DT=.015

def legacy_models(out):
    # Reverse ONLY the continuous->revolute changes in upstream commit
    # 125c3f2e85579c54a2693d1c6c5f48b1051d611a in generated copies.
    # This is a historical-control reconstruction, not the current model.
    generate(out,ROBOTS)
    evidence={}
    for name in ROBOTS:
        source=out/(name+".urdf")
        tree=ET.parse(source)
        before=ET.tostring(tree.getroot())
        changed=[]
        for j in tree.getroot().findall("joint"):
            if j.get("name") not in NAMES: continue
            limit=j.find("limit")
            if j.get("type")!="revolute" or limit is None:
                raise ValueError("Unexpected current URDF")
            changed.append((j.get("name"),list(j).index(limit),limit))
            j.set("type","continuous")
            j.remove(limit)
        if len(changed)!=12: raise ValueError("Expected 12 joints")
        dest=out/(name+"_legacy.urdf")
        tree.write(dest,encoding="utf-8",xml_declaration=True)
        # Restore the exact removed XML element, including its tail whitespace.
        check=ET.parse(dest).getroot()
        by_name={j.get("name"):j for j in check.findall("joint")}
        for name_key,index,limit in changed:
            j=by_name[name_key]
            if j.get("type")!="continuous" or j.find("limit") is not None:
                raise ValueError("Unexpected legacy joint structure")
            j.set("type","revolute")
            j.insert(index,limit)
        if ET.tostring(check)!=before:
            raise ValueError("Unexpected non-limit model change")
        evidence[name]={"current_color_sha256":hashlib.sha256(source.read_bytes()).hexdigest(),
                        "legacy_sha256":hashlib.sha256(dest.read_bytes()).hexdigest()}
    return evidence

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--legacy-demo",action="store_true",required=True,
                   help="Explicit historical simulation: 35 N.m, gravity -50, continuous joints; no hardware inference")
    p.add_argument("--headless",action="store_true")
    p.add_argument("--seconds",type=int,default=15)
    p.add_argument("--profile",choices=["original","slow"],default="original")
    a=p.parse_args()
    out=a.out.resolve()
    if out.exists() or out==ROOT or ROOT in out.parents or not 3<=a.seconds<=30:
        p.error("New external output and duration 3-30 seconds required")
    import pybullet as pb
    import pybullet_data
    out.mkdir(parents=True)
    evidence=legacy_models(out/"models")
    limits=current_limits()
    neutral=OriginalGait().targets(walking=False)
    violations={n:math.degrees(v) for n,v in neutral.items() if not limits[n][0]<=v<=limits[n][1]}
    print("LEGACY_DEMO_ONLY: continuous joints, original 35 N.m command, gravity -50; NOT current hardware",flush=True)
    print("CURRENT_MODEL_NEUTRAL_TARGET_VIOLATIONS_DEG",violations,flush=True)
    cid=pb.connect(pb.DIRECT if a.headless else pb.GUI)
    if cid<0: raise RuntimeError("PyBullet connection failed")
    robots={}
    data={}
    reason="completed"
    try:
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        plane=pb.loadURDF("plane.urdf")
        pb.setGravity(0,0,-50)
        pb.setTimeStep(DT)
        # Match original call; plane has a base link only, so report if ignored.
        try: pb.changeDynamics(plane,0,rollingFriction=1000)
        except pb.error: print("Original plane link 0 friction call unsupported",flush=True)
        for i,name in enumerate(ROBOTS):
            rid=pb.loadURDF(str(out/"models"/(name+"_legacy.urdf")),[0,(i-1)*.65,.3],
                           [0,0,0,1],useFixedBase=False)
            ids={pb.getJointInfo(rid,j)[1].decode():j for j in range(pb.getNumJoints(rid))}
            if any(ids.get(n)!=j+1 for j,n in enumerate(NAMES)):
                raise RuntimeError("Historical joint-index mapping mismatch")
            gait=OriginalGait()
            # Explicit initial configuration to avoid starting in the zero-angle
            # straight-leg pose; unlike upstream GUI, initialize once at IK neutral.
            for n,q in neutral.items(): pb.resetJointState(rid,ids[n],q)
            robots[name]=(rid,ids,gait)
            data[name]={"max_abs_velocity_rad_s":0.,"max_tilt_deg":0.,"min_height_m":.3,
                        "start_xyz":[0,(i-1)*.65,.3],"end_xyz":None,"samples":0,
                        "shin_touchdowns":dict.fromkeys([n for n in NAMES if n.endswith("shin")],0)}
        if not a.headless: pb.resetDebugVisualizerCamera(2.2,45,-25,[0,0,.2])
        ticks=round(a.seconds/DT)
        next_control=0.
        prev_contacts={n:set() for n in ROBOTS}
        # Original up-arrow values; slower candidate only changes timing and stride.
        params={} if a.profile=="original" else dict(phase_step=6.,lift=2.,stride=3.,body_x=1.)
        with (out/"trace.csv").open("x",newline="") as f:
            w=csv.writer(f)
            w.writerow(["time_s","robot","x_m","y_m","z_m","roll_deg","pitch_deg","max_joint_speed_rad_s","shin_contacts"])
            for step in range(ticks):
                if not pb.isConnected(cid): reason="window_closed"; break
                t=step*DT
                if t+1e-9>=next_control:
                    next_control+=CONTROL_DT
                    for rid,ids,gait in robots.values():
                        _,quat=pb.getBasePositionAndOrientation(rid)
                        roll,pitch,_=map(math.degrees,pb.getEulerFromQuaternion(quat))
                        target=gait.targets(roll,pitch,walking=t>=1.,**params)
                        for n,q in target.items():
                            pb.setJointMotorControl2(rid,ids[n],pb.POSITION_CONTROL,force=35,targetPosition=q)
                pb.stepSimulation()
                for name,(rid,ids,_) in robots.items():
                    pos,quat=pb.getBasePositionAndOrientation(rid)
                    roll,pitch,_=map(math.degrees,pb.getEulerFromQuaternion(quat))
                    states=pb.getJointStates(rid,list(ids[n] for n in NAMES))
                    vmax=max(abs(s[1]) for s in states)
                    contacts={c[3] for c in pb.getContactPoints(bodyA=rid,bodyB=plane) if c[9]>1.}
                    active={n for n in NAMES if n.endswith("shin") and ids[n] in contacts}
                    d=data[name]
                    for n in active-prev_contacts[name]: d["shin_touchdowns"][n]+=1
                    prev_contacts[name]=active
                    d["max_abs_velocity_rad_s"]=max(d["max_abs_velocity_rad_s"],vmax)
                    d["max_tilt_deg"]=max(d["max_tilt_deg"],abs(roll),abs(pitch))
                    d["min_height_m"]=min(d["min_height_m"],pos[2])
                    d["end_xyz"]=list(pos)
                    d["samples"]+=1
                    w.writerow([t+DT,name,*pos,roll,pitch,vmax,len(active)])
                if step%240==239: print("LEGACY",round(t+DT,1),{n: [round(x,3) for x in d["end_xyz"]] for n,d in data.items()},flush=True)
                if not a.headless: time.sleep(DT)
    except KeyboardInterrupt:
        reason="interrupted"
    finally:
        if pb.isConnected(cid): pb.disconnect(cid)
        for d in data.values():
            d["world_x_displacement_m"]=None if d["end_xyz"] is None else d["end_xyz"][0]-d["start_xyz"][0]
        result={"scope":"historical controller reproduction only","profile":a.profile,"reason":reason,
                "gravity_m_s2":-50,"command_force_Nm":35,"continuous_joints":True,
                "current_limit_violations_deg":violations,"models":evidence,"robots":data,
                "initialization":"one-time neutral IK reset at z=.3; one-second stance before forward",
                "formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        (out/"summary.json").write_text(json.dumps(result,indent=2,allow_nan=False))
        print(json.dumps(result,indent=2,allow_nan=False),flush=True)

if __name__=="__main__": main()
