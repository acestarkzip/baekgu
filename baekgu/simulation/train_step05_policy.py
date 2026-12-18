"""Explicitly requested original PPO training or gated teacher-student distillation."""
import argparse
import json
from pathlib import Path
import sys

import torch
from rsl_rl.runners import OnPolicyRunner, DistillationRunner
from isaaclab.app import AppLauncher
from step05_policy_cfg import ROOT, configuration, digest, teacher_gate, verify_weights, assets_identity, PROFILE

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("--task",choices=["flat","rough","student"],required=True)
p.add_argument("--assets",type=Path,required=True)
p.add_argument("--out",type=Path,required=True)
p.add_argument("--num_envs",type=int,default=512)
p.add_argument("--iterations",type=int,required=True)
p.add_argument("--teacher",type=Path)
p.add_argument("--teacher-report",type=Path)
p.add_argument("--allow-training",action="store_true",required=True)
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
a.out=a.out.resolve(); a.assets=a.assets.resolve()
if not a.headless or a.out.exists() or a.out==ROOT or ROOT in a.out.parents or not 1<=a.num_envs<=1024 or not 1<=a.iterations<=1500:
    p.error("Explicit headless training, new external output, 1-1024 envs and 1-1500 iterations required")
if a.task=="student":
    if not a.teacher or not a.teacher_report: p.error("Teacher and completed STEP05 evidence required")
    a.teacher=a.teacher.resolve()
    teacher_gate(json.loads(a.teacher_report.read_text()),a.teacher,a.assets)
    teacher_sha=verify_weights(a.teacher,"flat")
elif a.teacher or a.teacher_report: p.error("Teacher options only for student")
if not (a.assets/"baekgu"/"baekgu.usd").is_file(): p.error("Existing white USD required")
a.out.mkdir(parents=True)
app=AppLauncher(a).app
import gymnasium as gym
import isaaclab.sim as su
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from isaaclab.utils.io import dump_yaml
sys.path.insert(0,str(ROOT))
import isaac_lab

def main():
    cfg,agent,gymid,Runner=configuration(a.task,play=False)
    cfg.scene.robot.spawn.usd_path=str(a.assets/"baekgu"/"baekgu.usd")
    cfg.scene.num_envs=a.num_envs
    cfg.seed=42
    agent.seed=42
    agent.max_iterations=a.iterations
    env=RslRlVecEnvWrapper(gym.make(gymid,cfg=cfg),clip_actions=getattr(agent,"clip_actions",None))
    try:
        runner=Runner(env,agent.to_dict(),log_dir=str(a.out),device=agent.device)
        if a.task=="student":
            runner.load(str(a.teacher),load_optimizer=False)
        dump_yaml(str(a.out/"params"/"env.yaml"),cfg)
        dump_yaml(str(a.out/"params"/"agent.yaml"),agent)
        print("STEP05_TRAIN_START",a.task,a.num_envs,a.iterations,flush=True)
        runner.learn(num_learning_iterations=a.iterations,init_at_random_ep_len=True)
        final=a.out/"final.pt"
        runner.save(str(final))
        verify_weights(final,a.task)
        summary={"task":a.task,"profile":PROFILE,"iterations":a.iterations,"num_envs":a.num_envs,
                 "checkpoint":str(final),"checkpoint_sha256":digest(final),"asset_identity":assets_identity(a.assets),
                 "teacher_sha256":teacher_sha if a.task=="student" else None,
                 "status":"TRAINED_NOT_EVALUATED","formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        if a.task=="student" and digest(a.teacher)!=teacher_sha: raise RuntimeError("Teacher changed during training")
        tmp=a.out/"training.tmp"; tmp.write_text(json.dumps(summary,indent=2)); tmp.replace(a.out/"training.json")
        print(json.dumps(summary,indent=2),flush=True)
    finally:
        context=su.SimulationContext.instance()
        if context is not None and hasattr(context,"_disable_app_control_on_stop_handle"):
            context._disable_app_control_on_stop_handle=True
        env.close()
if __name__=="__main__":
    try: main()
    finally:
        app.set_setting("/app/fastShutdown",True)
        app.close(wait_for_replicator=False,skip_cleanup=False)
