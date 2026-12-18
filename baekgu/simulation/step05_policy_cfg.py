"""STEP05 shared original-task adapter. No new PPO algorithm or reward design."""
from pathlib import Path
import hashlib
import json

ROOT=Path(__file__).resolve().parents[2]
NAMES=("baekgu","hwanggu","heukgu")
FAILED_LOCAL_SHA="75b112cd9ab1a65ed308df2fc684544eb09b38f9b26f807137da2a1a9e43c67a"
PROFILE="upstream_capped_v1"

def digest(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda:f.read(1024*1024),b""): h.update(block)
    return h.hexdigest()

def assets_identity(folder):
    return {n:{str(p.relative_to(folder/n)):digest(p) for p in sorted((folder/n).rglob("*")) if p.is_file()} for n in NAMES}

def teacher_gate(report,checkpoint,assets):
    from trio_smooth_metrics import assess,sustained_failures
    if (report.get("policy_task")!="flat" or report.get("step05_profile")!=PROFILE
        or report.get("profile")!="raw" or report.get("development_screen")!="PASS"
        or report.get("checkpoint_sha256")!=digest(checkpoint)
        or report.get("asset_identity")!=assets_identity(assets)
        or report.get("steps")!=600 or report.get("requested_forward_m_s")!=.15
        or report.get("sampled_action_shape")!=[3,12]
        or assess(report) or sustained_failures(report)):
        raise ValueError("A completed STEP05 flat teacher screen for these exact weights/assets is required")

def configuration(task,play):
    from isaac_lab.flat_env_cfg import YertleFlatEnvCfg,YertleFlatEnvCfg_PLAY
    from isaac_lab.rough_env_cfg import YertleRoughEnvCfg,YertleRoughEnvCfg_PLAY
    from isaac_lab.distill_env_cfg import YertleFlatDistillEnvCfg
    from isaac_lab.rsl_rl_ppo_cfg import YertleFlatPPORunnerCfg,YertleRoughPPORunnerCfg
    from isaac_lab.rsl_rl_distill_cfg import YertleFlatDistillationRunnerCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from rsl_rl.runners import OnPolicyRunner,DistillationRunner
    if task=="flat":
        cfg=(YertleFlatEnvCfg_PLAY if play else YertleFlatEnvCfg)()
        agent=YertleFlatPPORunnerCfg()
        gymid="Isaac-Velocity-Flat-Yertle-Play-v0" if play else "Isaac-Velocity-Flat-Yertle-v0"
    elif task=="rough":
        cfg=(YertleRoughEnvCfg_PLAY if play else YertleRoughEnvCfg)()
        agent=YertleRoughPPORunnerCfg()
        gymid="Isaac-Velocity-Rough-Yertle-Play-v0" if play else "Isaac-Velocity-Rough-Yertle-v0"
    elif task=="student":
        cfg=YertleFlatDistillEnvCfg()
        agent=YertleFlatDistillationRunnerCfg()
        gymid="Isaac-Velocity-Flat-Yertle-Distill-v0"
    else: raise ValueError(task)
    # Correct deprecated limit fields only. Original rewards, network,
    # observation ordering, nominal pose and solver settings unchanged.
    cfg.scene.robot.actuators["legs"]=ImplicitActuatorCfg(
        joint_names_expr=[".*_shoulder",".*_thigh",".*_shin"],
        effort_limit_sim=3.,velocity_limit_sim=10.,stiffness=25.,damping=.5)
    if play:
        cfg.observations.policy.enable_corruption=False
        if task=="student": cfg.observations.student.enable_corruption=False
        cfg.events.base_external_force_torque=None
        cfg.events.push_robot=None
        cfg.scene.env_spacing=2.5
    return cfg,agent,gymid,DistillationRunner if task=="student" else OnPolicyRunner

def verify_weights(path,task):
    # Explicit trusted local files only. Inspect safely before upstream runner.load.
    import torch
    data=torch.load(str(path),map_location="cpu",weights_only=True)
    state=data.get("model_state_dict",{})
    prefix="student." if task=="student" else "actor."
    if not any(k.startswith(prefix) for k in state):
        raise ValueError("Checkpoint has no expected "+prefix+" weights")
    if any(not torch.isfinite(v).all().item() for k,v in state.items() if torch.is_tensor(v) and v.is_floating_point()):
        raise ValueError("Nonfinite weights")
    return digest(path)

if __name__=="__main__":
    assert len(FAILED_LOCAL_SHA)==64
    print("STEP05_CONFIG_IMPORT PASS; Isaac runtime NOT_RUN")
