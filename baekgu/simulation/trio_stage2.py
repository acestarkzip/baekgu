"""TRIO simulation-only staged experiment. No hardware IO or G01 certification."""
import argparse
import csv
import faulthandler
import hashlib
import json
import math
from pathlib import Path
import sys

from isaaclab.app import AppLauncher

ROOT = Path(__file__).resolve().parents[2]
NAMES = ("baekgu", "hwanggu", "heukgu")
LEGS = ("lf", "rf", "lb", "rb")
EXPECTED = {f"{leg}_{joint}" for leg in LEGS for joint in ("shoulder", "thigh", "shin")}
DT = 1 / 120
p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--assets", type=Path, required=True)
p.add_argument("--out", type=Path, required=True)
p.add_argument("--mode", choices=["close_probe", "joints", "stand", "balance", "gait"], required=True)
p.add_argument("--variant", choices=["control", "solver"], default="control")
p.add_argument("--prior", type=Path)
p.add_argument("--diagnostic-fast", action="store_true", help="Exploratory physics only; never full shutdown certification")
p.add_argument("--trials", type=int, choices=[1, 10], default=10)
AppLauncher.add_app_launcher_args(p)
a = p.parse_args()
out = a.out.resolve()
assets = a.assets.resolve()
if out.exists() or ROOT == out or ROOT in out.parents:
    p.error("Need new external output directory")
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
paths = {n: assets / n / f"{n}.usd" for n in NAMES}
if not all(path.is_file() for path in paths.values()):
    p.error("Missing trio USDs; use launcher")
# Hash the complete per-robot USD dependency directory (not only wrapper).
fingerprint = {n: {str(f.relative_to(path.parent)): digest(f)
                   for f in sorted(path.parent.rglob("*")) if f.is_file()}
               for n, path in paths.items()}
identity = dict(assets=fingerprint, variant=a.variant, shutdown_policy="diagnostic_fast" if a.diagnostic_fast else "full", code=digest(Path(__file__)),
                gait_code=digest(ROOT / "baekgu/control/experimental_gait.py"),
                cfg_code=digest(ROOT / "isaac_lab/yertle_cfg.py"))
previous = {"stand": "joints", "balance": "stand", "gait": "balance"}.get(a.mode)
if previous:
    if a.prior is None:
        p.error("Prior stage required")
    prior = json.loads((a.prior / "summary.json").read_text())
    execution = json.loads((a.prior / "execution.json").read_text())
    gate_ok = (execution.get("status") == "BLOCKED" and execution.get("diagnostic_status") == "PASS" and execution.get("shutdown_policy") == "diagnostic_fast") if a.diagnostic_fast else execution.get("status") == "PASS"
    if (prior.get("mode") != previous or prior.get("status") != "PASS"
        or prior.get("identity") != identity or not gate_ok
        or execution.get("summary_sha256") != digest(a.prior / "summary.json")):
        p.error("Prior stage failed, incomplete, or identity mismatch")
    if previous == "stand" and prior.get("completed_cases") != 10:
        p.error("Ten standing trials required before balance")
out.mkdir(parents=True)
app = AppLauncher(a).app

import torch
import isaaclab.sim as su
from isaaclab.assets import Articulation
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
sys.path.insert(0, str(ROOT / "isaac_lab"))
from yertle_cfg import YERTLE_CFG
sys.path.insert(0, str(ROOT / "baekgu/control"))
from experimental_gait import offsets, smooth

def angles(q):
    w,x,y,z = q
    return (math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
            math.degrees(math.asin(max(-1., min(1.,2*(w*y-z*x))))),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def run():
    fixed = a.mode in ("joints", "close_probe")
    sim = su.SimulationContext(su.SimulationCfg(dt=DT, device=a.device))
    sim.set_camera_view([2.3, 2.3, 1.35], [0, 0, .2])
    ground = su.GroundPlaneCfg()
    ground.func("/World/Ground", ground)
    light = su.DomeLightCfg(intensity=2000.)
    light.func("/World/Light", light)
    robots, sensors = {}, {}
    for i,n in enumerate(NAMES):
        cfg = YERTLE_CFG.replace(prim_path=f"/World/{n}")
        cfg.spawn.usd_path = str(paths[n])
        cfg.init_state.pos = (0., (i-1)*.70, .45 if fixed else .25)
        cfg.spawn.articulation_props.fix_root_link = fixed
        if a.variant == "solver":
            cfg.spawn.articulation_props.solver_position_iteration_count = 8
            cfg.spawn.articulation_props.solver_velocity_iteration_count = 2
        cfg.actuators["legs"] = ImplicitActuatorCfg(
            joint_names_expr=[".*_shoulder", ".*_thigh", ".*_shin"],
            stiffness=25., damping=.5, effort_limit_sim=3., velocity_limit_sim=10.)
        robots[n] = Articulation(cfg)
        if not fixed:
            sensors[n] = ContactSensor(ContactSensorCfg(
                prim_path=f"/World/{n}/.*", update_period=0., history_length=0))
    sim.reset()
    meta = {}
    for n,r in robots.items():
        names = list(r.joint_names)
        if len(names)!=12 or set(names)!=EXPECTED or r.is_fixed_base!=fixed:
            raise RuntimeError(f"{n}: invalid articulation")
        q0 = r.data.default_joint_pos.clone()
        lo,hi = r.data.joint_pos_limits[...,0],r.data.joint_pos_limits[...,1]
        if not ((q0>lo)&(q0<hi)).all().item():
            raise RuntimeError(f"{n}: nominal pose out of limits")
        bodies = list(sensors[n].body_names) if not fixed else []
        feet = [bodies.index(f"{l}_shin") for l in LEGS] if not fixed else []
        other = [j for j in range(len(bodies)) if j not in feet]
        if not fixed and (set(bodies)!=set(r.body_names) or not other):
            raise RuntimeError(f"{n}: incomplete contact coverage")
        meta[n] = dict(names=names,q0=q0,lo=lo,hi=hi,bodies=bodies,feet=feet,other=other)
    if a.mode == "close_probe":
        # Short representative startup/step/close test, never joint qualification.
        for _ in range(120):
            if not app.is_running():
                raise RuntimeError("Probe interrupted")
            for n,r in robots.items():
                r.set_joint_position_target(meta[n]["q0"])
                r.write_data_to_sim()
            sim.step()
            for r in robots.values():
                r.update(DT)
                if not torch.isfinite(r.data.joint_pos).all().item():
                    raise RuntimeError("Probe nonfinite")
        summary=dict(mode=a.mode,status="PASS",identity=identity,completed_cases=1,
            expected_cases=1,sim_steps=120,scope="shutdown probe only; no physics qualification",
            full_g01="NOT_VERIFIED",purchase="HOLD")
        tmp=out/"summary.tmp"
        tmp.write_text(json.dumps(summary,indent=2,allow_nan=False))
        tmp.replace(out/"summary.json")
        print("CLOSE_PROBE_STEPS_DONE; no joint qualification",flush=True)
        return True
    cases = ["joint_sweep"] if fixed else list(range(a.trials)) if a.mode=="stand" else list(LEGS) if a.mode=="balance" else ["forward"]
    results = []
    for case in cases:
        for n,r in robots.items():
            root = r.data.default_root_state.clone()
            if not fixed:
                r.write_root_pose_to_sim(root[:,:7])
                r.write_root_velocity_to_sim(torch.zeros_like(root[:,7:]))
            q0=meta[n]["q0"]
            r.write_joint_state_to_sim(q0,torch.zeros_like(q0))
            r.reset()
            if not fixed: sensors[n].reset()
        rows={n:[] for n in NAMES}
        joint_checks=[]
        stop=None
        sample=0
        path=out/f"case_{case}.csv"
        with path.open("x",newline="") as f:
            writer=csv.writer(f)
            canonical=sorted(EXPECTED)
            writer.writerow(["sample","time_s","phase","robot","x_m","y_m","z_m","roll_deg","pitch_deg","yaw_rad","support_shins","nonshin_contact","peak_normal_N","normal_forces_by_body_N_json"]
                +[j+"_"+field for field in ("q_rad","v_rad_s","target_rad","pd_proxy_Nm") for j in canonical])
            def tick(targets, phase):
                nonlocal sample,stop
                if not app.is_running(): raise RuntimeError("App closed before completion")
                proxies={}
                for n,r in robots.items():
                    m=meta[n]; q=targets[n]
                    if not ((q>m["lo"])&(q<m["hi"])).all().item():
                        raise RuntimeError(f"{n}: target outside limits")
                    proxies[n]=25.*(q-r.data.joint_pos)-.5*r.data.joint_vel
                    r.set_joint_position_target(q)
                    r.write_data_to_sim()
                sim.step()
                sample+=1
                for n,r in robots.items():
                    m=meta[n]
                    r.update(DT)
                    q,v,state=r.data.joint_pos,r.data.joint_vel,r.data.root_state_w[0]
                    if not (torch.isfinite(q).all()&torch.isfinite(v).all()&torch.isfinite(state).all()&torch.isfinite(proxies[n]).all()).item():
                        raise RuntimeError(f"{n}: nonfinite state")
                    x,y,z=state[:3].tolist()
                    roll,pitch,yaw=angles(state[3:7].tolist())
                    active=set(); nonshin=False; peak=None; normal_record={}
                    if not fixed:
                        s=sensors[n]; s.update(DT)
                        force=s.data.net_forces_w
                        if tuple(force.shape)!=(1,len(m["bodies"]),3) or not torch.isfinite(force).all().item():
                            raise RuntimeError(f"{n}: invalid contact telemetry")
                        normal=force[0].norm(dim=-1).tolist()
                        normal_record=dict(zip(m["bodies"],normal))
                        active={leg for leg,j in zip(LEGS,m["feet"]) if normal[j]>=1.}
                        nonshin=any(normal[j]>=1. for j in m["other"])
                        peak=max(normal)
                    vel=float(v.abs().max())
                    rows[n].append(dict(t=sample*DT,x=x,y=y,z=z,roll=roll,pitch=pitch,yaw=yaw,
                        active=active,nonshin=nonshin,vel=vel,peak=peak,
                        saturation=(proxies[n].abs()>3.+1e-6)[0].tolist()))
                    order=[m["names"].index(j) for j in canonical]
                    writer.writerow([sample,sample*DT,phase,n,x,y,z,roll,pitch,yaw,
                        len(active) if not fixed else "",int(nonshin) if not fixed else "",peak,json.dumps(normal_record)]
                        +[float(t[0,j]) for t in (q,v,targets[n],proxies[n]) for j in order])
                    if ((q<m["lo"]-.02)|(q>m["hi"]+.02)).any().item():
                        stop=stop or f"{n}:joint_limit"
                    if not fixed and (z<.12 or abs(roll)>45 or abs(pitch)>45 or nonshin):
                        stop=stop or f"{n}:fall_or_nonshin_contact"
                if not fixed:
                    for i,n in enumerate(NAMES):
                        for k in NAMES[i+1:]:
                            r,s=rows[n][-1],rows[k][-1]
                            if math.hypot(r["x"]-s["x"],r["y"]-s["y"])<.35:
                                stop=stop or "inter_robot_separation"
                if sample%120==0: print(f"PROGRESS {a.mode} {case} {sample*DT:.1f}s",flush=True)
                return stop is None
            def neutral():
                return {n:m["q0"].clone() for n,m in meta.items()}
            def hold(targets,seconds,phase):
                for _ in range(round(seconds/DT)):
                    if not tick(targets,phase): return False
                return True
            if fixed:
                hold(neutral(),1.,"settle")
                for n in NAMES:
                    for j,name in enumerate(meta[n]["names"]):
                        if stop or not hold(neutral(),.5,"neutral"): break
                        before={k:r.data.joint_pos.clone() for k,r in robots.items()}
                        targets=neutral(); targets[n][0,j]+=.10
                        if not hold(targets,1.,f"{n}:{name}"): break
                        actual=robots[n].data.joint_pos
                        delta=float(actual[0,j]-before[n][0,j])
                        error=abs(float(actual[0,j]-targets[n][0,j]))
                        cross=max(float((robots[k].data.joint_pos-before[k]).abs().max()) for k in NAMES if k!=n)
                        joint_checks.append(dict(robot=n,joint=name,delta_rad=delta,error_rad=error,cross_robot_final_delta_rad=cross,
                            status="PASS" if delta>=.04 and error<=.05 and cross<=.05 else "FAIL"))
                    if stop: break
                if not stop: hold(neutral(),1.,"neutral")
                expected_samples=6720
            else:
                duration=30 if a.mode=="stand" else 7 if a.mode=="balance" else 15
                expected_samples=round(duration/DT)
                for i in range(expected_samples):
                    t=i*DT; targets=neutral(); phase="stand"
                    if a.mode=="balance":
                        phase="settle" if t<2 else "lift" if t<5 else "recover"
                        gain=smooth(t-2)*smooth(5-t)
                        for n in NAMES:
                            names=meta[n]["names"]
                            targets[n][0,names.index(f"{case}_thigh")]-=.09*gain
                            targets[n][0,names.index(f"{case}_shin")]+=.18*gain
                    elif a.mode=="gait":
                        phase="settle" if t<2 else "walk" if t<12 else "recover"
                        gain=smooth(t-2)*smooth(12-t)
                        for k,n in enumerate(NAMES):
                            delta,_=offsets("crawl","forward",max(0.,t-2)+k*.2,gain)
                            for j,name in enumerate(meta[n]["names"]): targets[n][0,j]+=delta[name]
                    if not tick(targets,phase): break
        metrics={}
        for n,rr in rows.items():
            if not rr: raise RuntimeError("Missing samples")
            rms=lambda key: math.sqrt(sum(r[key]**2 for r in rr)/len(rr))
            tail=rr[-120:]
            drift=max(r["z"] for r in tail)-min(r["z"] for r in tail)
            speed=max(r["vel"] for r in rr)
            settled=[r for r in rr if r["t"]>=2.]
            support=sum(len(r["active"])==4 for r in settled)/max(1,len(settled))
            recovery=sum(len(r["active"])==4 for r in tail)/len(tail)
            ok=stop is None and len(rr)==expected_samples and speed<=10.1
            m=dict(samples=len(rr),roll_rms_deg=rms("roll"),pitch_rms_deg=rms("pitch"),
                   min_height_m=min(r["z"] for r in rr),final_1s_range_m=drift,max_abs_velocity_rad_s=speed,
                   four_support_fraction_after_2s=support if not fixed else None,
                   recovered_four_support_fraction=recovery if not fixed else None,
                   nonshin_contact_samples=sum(r["nonshin"] for r in rr) if not fixed else None,
                   peak_normal_N=max(r["peak"] for r in rr) if not fixed else None,
                   pd_proxy_saturation_fraction={j:sum(r["saturation"][i] for r in rr)/len(rr) for i,j in enumerate(meta[n]["names"])})
            if fixed:
                checks=[j for j in joint_checks if j["robot"]==n]
                ok &= len(checks)==12 and all(j["status"]=="PASS" for j in checks)
            elif a.mode=="stand":
                ok &= rms("roll")<=5 and rms("pitch")<=5 and drift<=.02 and support>=.95
            elif a.mode=="balance":
                held=[r for r in rr if 3.1<=r["t"]<=3.9]
                fraction=sum(case not in r["active"] and set(LEGS)-{case}<=r["active"] for r in held)/max(1,len(held))
                m["three_support_fraction"]=fraction
                ok &= bool(held) and fraction>=.8 and recovery>=.95 and rms("roll")<=10 and rms("pitch")<=10 and drift<=.02
            else:
                start=min(rr,key=lambda r:abs(r["t"]-2.))
                end=rr[-1]
                forward=(end["x"]-start["x"])*math.cos(start["yaw"])+(end["y"]-start["y"])*math.sin(start["yaw"])
                m["forward_displacement_m"]=forward
                ok &= forward>=.03 and recovery>=.95 and rms("roll")<=10 and rms("pitch")<=10 and drift<=.02
            m["status"]="PASS" if ok else "FAIL"
            metrics[n]=m
        result=dict(case=case,stop=stop,robots=metrics,joint_checks=joint_checks,trace_sha256=digest(path))
        results.append(result)
        ok=all(m["status"]=="PASS" for m in metrics.values())
        status="PASS" if ok and len(results)==len(cases) else "FAIL" if not ok else "INCOMPLETE"
        summary=dict(mode=a.mode,status=status,identity=identity,completed_cases=len(results),
            expected_cases=len(cases),results=results,full_g01="NOT_VERIFIED",purchase="HOLD",
            physical_drive_torque="NOT_VERIFIED",contact_scope="shin link proxy; no self contact; partner unknown",
            prior_summary_sha256=digest(a.prior/"summary.json") if previous else None)
        tmp=out/"summary.tmp"; tmp.write_text(json.dumps(summary,indent=2,allow_nan=False)); tmp.replace(out/"summary.json")
        print(f"TRIO {a.mode} {case}: {status}",flush=True)
        if not ok: return False
    return True

if __name__=="__main__":
    try:
        ok=run()
        if ok:
            print("TRIO_PHYSICS_COMPLETED_BEFORE_CLOSE",flush=True)
    finally:
        print("CLOSING_APP",flush=True)
        # Shutdown-only workaround for the standalone STOP callback render loop.
        # Do not stop or clear physics before the callback is disabled.
        context=su.SimulationContext.instance()
        if context is not None:
            if not hasattr(context,"_disable_app_control_on_stop_handle"):
                raise RuntimeError("Unsupported STOP callback API; shutdown not certified")
            context._disable_app_control_on_stop_handle=True
            print("STOP_RENDER_CALLBACK_DISABLED_FOR_SHUTDOWN",flush=True)
        # Isaac Sim 5.1 defaults to fastShutdown=True, which can terminate
        # Python before close returns. Require full extension teardown.
        import carb
        settings=carb.settings.get_settings()
        # Only the explicitly requested development lane may use Kit fast exit.
        # Never skip cleanup or relabel a fast exit as full extension teardown.
        app.set_setting("/app/fastShutdown",a.diagnostic_fast)
        if isinstance(getattr(app,"config",None),dict):
            app.config["fast_shutdown"]=a.diagnostic_fast
        if settings.get("/app/fastShutdown") != a.diagnostic_fast:
            raise RuntimeError("Could not apply shutdown policy")
        print("DIAGNOSTIC_FAST_SHUTDOWN_REQUESTED" if a.diagnostic_fast else "FULL_EXTENSION_SHUTDOWN_REQUESTED",flush=True)
        # No Replicator capture/workflows in this test; retain full Kit cleanup.
        faulthandler.dump_traceback_later(30,repeat=True)
        try:
            app.close(wait_for_replicator=False,skip_cleanup=False)
        finally:
            faulthandler.cancel_dump_traceback_later()
        print("APP_CLOSE_RETURNED",flush=True)
    raise SystemExit(0 if ok else 1)
