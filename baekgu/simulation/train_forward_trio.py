"""Warm-start original Yertle PPO, forward-only candidate, no hardware IO."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import torch
from rsl_rl.runners import OnPolicyRunner
from isaaclab.app import AppLauncher

ROOT=Path(__file__).resolve().parents[2]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument("--checkpoint",type=Path,required=True)
p.add_argument("--usd",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--num_envs",type=int,default=512)
p.add_argument("--max_iterations",type=int,default=600)
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
a.out=a.out.resolve()
a.checkpoint=a.checkpoint.resolve()
a.usd=a.usd.resolve()
if a.out.exists() or a.out==ROOT or ROOT in a.out.parents or not a.checkpoint.is_file() or not a.usd.is_file():
    p.error("New external output, trusted checkpoint and existing USD required")
if not 1<=a.num_envs<=2048 or not 1<=a.max_iterations<=2000:
    p.error("Invalid training budget")
a.out.mkdir(parents=True)
app=AppLauncher(a).app

import gymnasium as gym
import isaaclab.sim as su
from isaaclab.utils.io import dump_yaml
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
sys.path.insert(0,str(ROOT))
import isaac_lab
from isaac_lab.flat_env_cfg import YertleFlatEnvCfg
from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg
from trio_forward_cfg import apply_forward_v1

def disable_stop_callback():
    context=su.SimulationContext.instance()
    if context is not None and hasattr(context,"_disable_app_control_on_stop_handle"):
        context._disable_app_control_on_stop_handle=True

def main():
    cfg=apply_forward_v1(YertleFlatEnvCfg())
    cfg.scene.robot.spawn.usd_path=str(a.usd)
    cfg.scene.num_envs=a.num_envs
    cfg.seed=42
    agent=YertleFlatPPORunnerCfg()
    agent.seed=42
    agent.max_iterations=a.max_iterations
    agent.save_interval=100
    agent.algorithm.learning_rate=3e-4
    agent.algorithm.schedule="fixed"
    env=gym.make("Isaac-Velocity-Flat-Yertle-v0",cfg=cfg)
    env=RslRlVecEnvWrapper(env,clip_actions=getattr(agent,"clip_actions",None))
    try:
        runner=OnPolicyRunner(env,agent.to_dict(),log_dir=str(a.out),device=agent.device)
        runner.load(str(a.checkpoint),load_optimizer=False)
        runner.current_learning_iteration=0
        dump_yaml(str(a.out/"params"/"env.yaml"),cfg)
        dump_yaml(str(a.out/"params"/"agent.yaml"),agent)
        print("FORWARD_REFINE_START",flush=True)
        runner.learn(num_learning_iterations=a.max_iterations,init_at_random_ep_len=True)
        final=a.out/"forward_final.pt"
        runner.save(str(final))
        summary={"status":"TRAINING_COMPLETED","checkpoint":str(final),
                 "checkpoint_sha256":hashlib.sha256(final.read_bytes()).hexdigest(),
                 "parent_sha256":hashlib.sha256(a.checkpoint.read_bytes()).hexdigest(),
                 "config":"forward_v1","iterations":a.max_iterations,"num_envs":a.num_envs,
                 "formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        tmp=a.out/"training.tmp"
        tmp.write_text(json.dumps(summary,indent=2))
        tmp.replace(a.out/"training.json")
        print("FORWARD_REFINE_COMPLETE",flush=True)
    finally:
        disable_stop_callback()
        env.close()

if __name__=="__main__":
    try:
        main()
    finally:
        disable_stop_callback()
        app.set_setting("/app/fastShutdown",True)
        app.close(wait_for_replicator=False,skip_cleanup=False)
