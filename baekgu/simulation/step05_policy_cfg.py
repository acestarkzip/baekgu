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
    if (digest(checkpoint)==FAILED_LOCAL_SHA or report.get("policy_task")!="flat" or report.get("step05_profile")!=PROFILE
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

def self_test():
    import tempfile
    import copy
    with tempfile.TemporaryDirectory() as d:
        root=Path(d)
        ck=root/"teacher.pt"; ck.write_bytes(b"test weights; not torch")
        assets=root/"assets"
        for n in NAMES:
            (assets/n).mkdir(parents=True)
            (assets/n/(n+".usd")).write_bytes(n.encode())
        r=dict(forward_world_x_m=1.8,max_sampled_joint_velocity_rad_s=8.,min_sampled_root_height_m=.2,
            max_sampled_tilt_deg=8.,joint_accel_rms_rad_s2=10.,velocity_tracking_rmse_m_s=.03,lateral_drift_m=.01,
            resets=0,nonshin_contact_samples=0,shin_touchdowns=dict.fromkeys(("lf","rf","lb","rb"),6),
            second_half_forward_m=.9,second_half_touchdowns=dict.fromkeys(("lf","rf","lb","rb"),3))
        report=dict(policy_task="flat",step05_profile=PROFILE,profile="raw",development_screen="PASS",
            checkpoint_sha256=digest(ck),asset_identity=assets_identity(assets),steps=600,expected_steps=600,
            step_dt=.02,requested_forward_m_s=.15,sampled_action_shape=[3,12],reason="completed",
            robots={n:copy.deepcopy(r) for n in NAMES})
        teacher_gate(report,ck,assets)
        for k,v in (("development_screen","FAIL"),("policy_task","student"),("steps",599),("checkpoint_sha256","bad")):
            bad=copy.deepcopy(report); bad[k]=v
            try: teacher_gate(bad,ck,assets)
            except ValueError: pass
            else: raise AssertionError(k)
        bad=copy.deepcopy(report); bad["robots"]["heukgu"]["second_half_forward_m"]=0.
        try: teacher_gate(bad,ck,assets)
        except ValueError: pass
        else: raise AssertionError("stationary teacher")
        ck.write_bytes(b"changed")
        try: teacher_gate(report,ck,assets)
        except ValueError: pass
        else: raise AssertionError("changed weights")
    print("STEP05_TEACHER_GATE PASS (synthetic evidence; no RL runtime)")
if __name__=="__main__": self_test()
