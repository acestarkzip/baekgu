"""Three-color original PPO policy preview; simulation only, not certification."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

# Preserve upstream import order.
import h5py  # noqa: F401
import torch
from rsl_rl.runners import OnPolicyRunner
from isaaclab.app import AppLauncher

ROOT=Path(__file__).resolve().parents[2]
NAMES=("baekgu","hwanggu","heukgu")
p=argparse.ArgumentParser(description=__doc__)
p.add_argument("--checkpoint",type=Path,required=True)
p.add_argument("--policy-task",choices=["flat","rough","student"],help="Opt-in STEP05 original task and capped simulation profile")
p.add_argument("--assets",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--speed",type=float,default=.15)
p.add_argument("--steps",type=int,default=600)
p.add_argument("--profile",choices=["raw","mild","medium"],default="raw")
p.add_argument("--physics-config",choices=["original","forward_v1"],default="original")
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
a.checkpoint=a.checkpoint.resolve()
a.out=a.out.resolve()
if not a.checkpoint.is_file() or a.checkpoint.suffix!=".pt":
    p.error("Trusted local Yertle flat checkpoint required")
if not .1<=a.speed<=.3 or not 1<=a.steps<=1000:
    p.error("Speed .1-.3 m/s and 1-1000 steps")
if a.out.exists() or a.out==ROOT or ROOT in a.out.parents:
    p.error("New external output directory required")
paths=[str((a.assets/n/(n+".usd")).resolve()) for n in NAMES]
if not all(Path(x).is_file() for x in paths):
    p.error("Three color USDs required, converted with upstream merge-joints option")
if a.policy_task and (a.profile!="raw" or a.physics_config!="original" or a.steps!=600 or a.speed!=.15):
    p.error("STEP05 uses raw 600 steps at .15 m/s; no profile sweeps")
if a.policy_task:
    from step05_policy_cfg import verify_weights
    verified_sha=verify_weights(a.checkpoint,a.policy_task)
a.out.mkdir(parents=True)
app=AppLauncher(a).app

import gymnasium as gym
import isaaclab.sim as su
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
sys.path.insert(0,str(ROOT))
import isaac_lab  # noqa: F401
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg
from trio_smooth_metrics import filter_parameters, assess
from trio_forward_cfg import apply_forward_v1

def main():
    if a.policy_task:
        from step05_policy_cfg import configuration, assets_identity, PROFILE
        cfg,agent,gymid,Runner=configuration(a.policy_task,play=True)
    else:
        cfg=YertleFlatEnvCfg_PLAY()
        agent=YertleFlatPPORunnerCfg()
        gymid="Isaac-Velocity-Flat-Yertle-Play-v0"
        Runner=OnPolicyRunner
    if a.physics_config=="forward_v1":
        if a.profile!="raw": raise ValueError("Refined policy must first be evaluated without filtering")
        cfg=apply_forward_v1(cfg)
    cfg.scene.num_envs=3
    cfg.scene.replicate_physics=False
    cfg.seed=0
    original=cfg.scene.robot.spawn
    cfg.scene.robot.spawn=su.MultiUsdFileCfg(
        usd_path=paths,random_choice=False,
        rigid_props=original.rigid_props,articulation_props=original.articulation_props,
        activate_contact_sensors=original.activate_contact_sensors)
    cmd=cfg.commands.base_velocity
    cmd.heading_command=False
    cmd.rel_heading_envs=0.
    cmd.rel_standing_envs=0.
    cmd.debug_vis=False
    cmd.ranges.lin_vel_x=(a.speed,a.speed)
    cmd.ranges.lin_vel_y=(0.,0.)
    cmd.ranges.ang_vel_z=(0.,0.)
    cmd.resampling_time_range=(1000.,1000.)
    cfg.events.reset_base.params["pose_range"]={"x":(0.,0.),"y":(0.,0.),"yaw":(0.,0.)}
    cfg.events.reset_robot_joints.params["position_range"]=(1.,1.)
    # Nominal evaluation, not a training distribution change.
    cfg.events.add_base_mass=None
    cfg.events.physics_material=None
    cfg.episode_length_s=max(cfg.episode_length_s,a.steps*cfg.sim.dt*cfg.decimation+2.)
    cfg.viewer.eye=(4.5,4.5,2.6)
    cfg.viewer.lookat=(0.,0.,.2)
    env=gym.make(gymid,cfg=cfg)
    env=RslRlVecEnvWrapper(env,clip_actions=getattr(agent,"clip_actions",None))
    try:
        runner=Runner(env,agent.to_dict(),log_dir=None,device=agent.device)
        runner.load(str(a.checkpoint),load_optimizer=False) if a.policy_task else runner.load(str(a.checkpoint))
        policy=runner.get_inference_policy(device=env.unwrapped.device)
        obs=env.get_observations()
        if isinstance(obs,tuple): obs=obs[0]
        robot=env.unwrapped.scene["robot"]
        dt=float(env.unwrapped.step_dt)
        alpha, max_delta=filter_parameters(a.profile,dt,float(cfg.actions.joint_pos.scale))
        sensor=env.unwrapped.scene["contact_forces"]
        feet=[i for i,n in enumerate(sensor.body_names) if n.endswith("_shin")]
        if len(feet)!=4: raise RuntimeError("Expected four shin contact bodies")
        start=robot.data.root_pos_w.detach().clone()
        z_offset=env.unwrapped.scene.env_origins[:,2] if a.policy_task=="rough" else torch.zeros_like(start[:,2])
        action_shape=None
        midpoint=None
        max_v=torch.zeros(3,device=start.device)
        min_z=start[:,2].clone()-z_offset
        max_tilt=torch.zeros_like(max_v)
        sums=torch.zeros_like(max_v)
        resets=torch.zeros(3,dtype=torch.long,device=start.device)
        previous=None
        applied=None
        prev_v=None
        prev_contact=None
        acc_sq=torch.zeros_like(max_v)
        raw_sums=torch.zeros_like(max_v)
        tracking_sq=torch.zeros_like(max_v)
        touchdowns=torch.zeros((3,4),dtype=torch.long,device=start.device)
        nonshin_samples=torch.zeros(3,dtype=torch.long,device=start.device)
        late_touchdowns=torch.zeros_like(touchdowns)
        other=[i for i in range(len(sensor.body_names)) if i not in feet]
        count=0
        reason="completed"
        with (a.out/"trace.csv").open("x",newline="") as f:
            w=csv.writer(f)
            w.writerow(["step","time_s","robot","x_m","y_m","z_m","vx_body_m_s","joint_speed_max_rad_s","tilt_deg","action_delta_rms","reset","cmd_x","cmd_y","cmd_yaw","raw_action_delta_rms","joint_accel_rms_rad_s2","shin_contacts","nonshin_contact"])
            with torch.inference_mode():
                for step in range(1,a.steps+1):
                    if not app.is_running():
                        reason="window_closed"; break
                    actions=policy(obs)
                    action_shape=list(actions.shape)
                    if action_shape!=[3,12]:
                        reason="unexpected_action_shape"; break
                    if not torch.isfinite(actions).all().item():
                        reason="nonfinite_action"; break
                    raw_delta=torch.zeros_like(max_v) if previous is None else (actions-previous).square().mean(dim=1).sqrt()
                    previous=actions.clone()
                    old=applied
                    if a.profile=="raw":
                        applied=actions
                    else:
                        if applied is None: applied=torch.zeros_like(actions)
                        applied=applied+((actions-applied)*alpha).clamp(-max_delta,max_delta)
                    delta=torch.zeros_like(max_v) if old is None else (applied-old).square().mean(dim=1).sqrt()
                    obs,_,done,_=env.step(applied)
                    if isinstance(obs,tuple): obs=obs[0]
                    d=done.reshape(-1).bool()
                    pos=robot.data.root_pos_w
                    vx=robot.data.root_lin_vel_b[:,0]
                    jv=robot.data.joint_vel
                    v=jv.abs().amax(dim=1)
                    accel_sq=torch.zeros_like(max_v) if prev_v is None else ((jv-prev_v)/dt).square().mean(dim=1)
                    prev_v=jv.clone()
                    force=sensor.data.net_forces_w.norm(dim=-1)
                    contact=force[:,feet]>=1.
                    nonshin=(force[:,other]>=1.).any(dim=1)
                    if prev_contact is not None:
                        landed=(contact & ~prev_contact).long()
                        touchdowns+=landed
                        if step>a.steps//2: late_touchdowns+=landed
                    prev_contact=contact.clone()
                    tilt=torch.rad2deg(torch.acos((-robot.data.projected_gravity_b[:,2]).clamp(-1,1)))
                    command=env.unwrapped.command_manager.get_command("base_velocity")
                    if not all(torch.isfinite(t).all().item() for t in (pos,vx,v,tilt,command,force,accel_sq)):
                        reason="nonfinite_state"; break
                    resets+=d.long()
                    max_v=torch.maximum(max_v,v)
                    min_z=torch.minimum(min_z,pos[:,2]-z_offset)
                    max_tilt=torch.maximum(max_tilt,tilt)
                    sums+=delta
                    raw_sums+=raw_delta
                    acc_sq+=accel_sq
                    tracking_sq+=(vx-command[:,0]).square()
                    nonshin_samples+=nonshin.long()
                    count=step
                    if step==a.steps//2: midpoint=pos.detach().clone()
                    for i,n in enumerate(NAMES):
                        w.writerow([step,step*dt,n,*pos[i].tolist(),float(vx[i]),float(v[i]),float(tilt[i]),float(delta[i]),int(d[i]),*command[i].tolist(),float(raw_delta[i]),float(accel_sq[i].sqrt()),int(contact[i].sum()),int(nonshin[i])])
                    if d.any().item():
                        reason="episode_reset"; break
                    if step%50==0:
                        f.flush()
                        print("PREVIEW",step,"forward_m",(pos[:,0]-start[:,0]).tolist(),"body_vx",vx.tolist(),flush=True)
        results={}
        for i,n in enumerate(NAMES):
            results[n]={"forward_world_x_m":float(robot.data.root_pos_w[i,0]-start[i,0]) if not resets[i].item() else None,
                "max_sampled_joint_velocity_rad_s":float(max_v[i]),"min_sampled_root_height_m":float(min_z[i]),
                "max_sampled_tilt_deg":float(max_tilt[i]),"mean_action_delta_rms":float(sums[i]/max(count,1)),
                "raw_action_delta_rms":float(raw_sums[i]/max(count-1,1)),
                "joint_accel_rms_rad_s2":float((acc_sq[i]/max(count-1,1)).sqrt()),
                "velocity_tracking_rmse_m_s":float((tracking_sq[i]/max(count,1)).sqrt()),
                "lateral_drift_m":float(robot.data.root_pos_w[i,1]-start[i,1]) if not resets[i].item() else None,
                "shin_touchdowns":dict(zip([sensor.body_names[j] for j in feet],touchdowns[i].tolist())),
                "nonshin_contact_samples":int(nonshin_samples[i]),
                "second_half_forward_m":float(robot.data.root_pos_w[i,0]-midpoint[i,0]) if midpoint is not None and not resets[i].item() else None,
                "second_half_touchdowns":dict(zip([sensor.body_names[j] for j in feet],late_touchdowns[i].tolist())),
                "resets":int(resets[i])}
        summary={"scope":"original PPO colored preview, not certification", "checkpoint":str(a.checkpoint),
            "checkpoint_sha256":hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),
            "assets":paths,"requested_forward_m_s":a.speed,"step_dt":dt,"steps":count,
            "expected_steps":a.steps,"profile":a.profile,"physics_config":a.physics_config,"filter_alpha":alpha,"max_action_delta":max_delta,
            "contact_scope":"sampled net normal contact; shin proxy; no contact partner attribution",
            "reason":reason,"robots":results,"purchase":"HOLD","formal_status":"NOT_VERIFIED"}
        summary["screening_failures"]=assess(summary)
        if a.policy_task:
            summary.update(policy_task=a.policy_task,step05_profile=PROFILE,asset_identity=assets_identity(a.assets.resolve()),
                sampled_action_shape=action_shape,effort_limit_sim_Nm=3.,velocity_limit_sim_rad_s=10.,
                height_reference="terrain env origin" if a.policy_task=="rough" else "world ground",
                scope="STEP05 raw original policy exploratory forward screen; not ROS control or hardware certification")
            if summary["checkpoint_sha256"]!=verified_sha: summary["screening_failures"].append("checkpoint changed during run")
            if a.policy_task=="rough": summary["screening_failures"].append("rough preview diagnostic only; no terrain-specific qualification")
        if a.physics_config=="forward_v1" or a.policy_task:
            from trio_smooth_metrics import sustained_failures
            summary["screening_failures"]+=sustained_failures(summary)
        summary["development_screen"]="PASS" if not summary["screening_failures"] else "FAIL"
        tmp=a.out/"summary.tmp"
        tmp.write_text(json.dumps(summary,indent=2,allow_nan=False))
        tmp.replace(a.out/"summary.json")
        print(json.dumps(summary,indent=2),flush=True)
    finally:
        context=su.SimulationContext.instance()
        if context is not None and hasattr(context,"_disable_app_control_on_stop_handle"):
            context._disable_app_control_on_stop_handle=True
        env.close()

if __name__=="__main__":
    try:
        main()
    finally:
        context=su.SimulationContext.instance()
        if context is not None and hasattr(context,"_disable_app_control_on_stop_handle"):
            context._disable_app_control_on_stop_handle=True
        app.set_setting("/app/fastShutdown",True)
        app.close(wait_for_replicator=False,skip_cleanup=False)
