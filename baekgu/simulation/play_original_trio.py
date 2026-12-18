"""Three-color original PPO policy preview; simulation only, not certification."""
import argparse
import csv
import hashlib
import json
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
p.add_argument("--assets",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--speed",type=float,default=.15)
p.add_argument("--steps",type=int,default=600)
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
a.out.mkdir(parents=True)
app=AppLauncher(a).app

import gymnasium as gym
import isaaclab.sim as su
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
sys.path.insert(0,str(ROOT))
import isaac_lab  # noqa: F401
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg_PLAY
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg

def main():
    cfg=YertleFlatEnvCfg_PLAY()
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
    agent=YertleFlatPPORunnerCfg()
    env=gym.make("Isaac-Velocity-Flat-Yertle-Play-v0",cfg=cfg)
    env=RslRlVecEnvWrapper(env,clip_actions=getattr(agent,"clip_actions",None))
    try:
        runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=agent.device)
        runner.load(str(a.checkpoint))
        policy=runner.get_inference_policy(device=env.unwrapped.device)
        obs=env.get_observations()
        if isinstance(obs,tuple): obs=obs[0]
        robot=env.unwrapped.scene["robot"]
        dt=float(env.unwrapped.step_dt)
        start=robot.data.root_pos_w.detach().clone()
        max_v=torch.zeros(3,device=start.device)
        min_z=start[:,2].clone()
        max_tilt=torch.zeros_like(max_v)
        sums=torch.zeros_like(max_v)
        resets=torch.zeros(3,dtype=torch.long,device=start.device)
        previous=None
        count=0
        reason="completed"
        with (a.out/"trace.csv").open("x",newline="") as f:
            w=csv.writer(f)
            w.writerow(["step","time_s","robot","x_m","y_m","z_m","vx_body_m_s","joint_speed_max_rad_s","tilt_deg","action_delta_rms","reset","cmd_x","cmd_y","cmd_yaw"])
            with torch.inference_mode():
                for step in range(1,a.steps+1):
                    if not app.is_running():
                        reason="window_closed"; break
                    actions=policy(obs)
                    if not torch.isfinite(actions).all().item():
                        reason="nonfinite_action"; break
                    delta=torch.zeros_like(max_v) if previous is None else (actions-previous).square().mean(dim=1).sqrt()
                    previous=actions.clone()
                    obs,_,done,_=env.step(actions)
                    if isinstance(obs,tuple): obs=obs[0]
                    d=done.reshape(-1).bool()
                    pos=robot.data.root_pos_w
                    vx=robot.data.root_lin_vel_b[:,0]
                    v=robot.data.joint_vel.abs().amax(dim=1)
                    tilt=torch.rad2deg(torch.acos((-robot.data.projected_gravity_b[:,2]).clamp(-1,1)))
                    command=env.unwrapped.command_manager.get_command("base_velocity")
                    if not all(torch.isfinite(t).all().item() for t in (pos,vx,v,tilt,command)):
                        reason="nonfinite_state"; break
                    resets+=d.long()
                    max_v=torch.maximum(max_v,v)
                    min_z=torch.minimum(min_z,pos[:,2])
                    max_tilt=torch.maximum(max_tilt,tilt)
                    sums+=delta
                    count=step
                    for i,n in enumerate(NAMES):
                        w.writerow([step,step*dt,n,*pos[i].tolist(),float(vx[i]),float(v[i]),float(tilt[i]),float(delta[i]),int(d[i]),*command[i].tolist()])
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
                "resets":int(resets[i])}
        summary={"scope":"original PPO colored preview, not certification", "checkpoint":str(a.checkpoint),
            "checkpoint_sha256":hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),
            "assets":paths,"requested_forward_m_s":a.speed,"step_dt":dt,"steps":count,
            "reason":reason,"robots":results,"purchase":"HOLD","formal_status":"NOT_VERIFIED"}
        (a.out/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False))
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
