"""STEP05 policy inventory, explicit replay, and opt-in original training supervisor."""
import argparse
import fcntl
import json
import os
from pathlib import Path
from run_trio_stage2 import run_child,clean,NAMES
from step05_policy_cfg import ROOT,digest,assets_identity,teacher_gate,FAILED_LOCAL_SHA,PROFILE

HERE=Path(__file__).resolve().parent

def inventory(root):
    # No torch deserialization, no downloads, no automatic selection or training.
    groups={}
    for base,dirs,files in os.walk(root,followlinks=False):
        dirs[:]=[d for d in dirs if not d.startswith(".") and not d.startswith("venv") and d not in ("meshes","assets","rosbag","configuration","__pycache__","node_modules")]
        candidates=[]
        for name in files:
            if name.endswith(".pt") and (name.startswith("model_") or name in ("final.pt","forward_final.pt","policy.pt","student.pt","teacher.pt")):
                path=Path(base)/name
                if not path.is_symlink() and path.is_file(): candidates.append(path)
        if not candidates: continue
        def order(path):
            s=path.stem
            return (s in ("final","forward_final"),int(s[6:]) if s.startswith("model_") and s[6:].isdigit() else -1,path.stat().st_mtime)
        latest=max(candidates,key=order)
        sha=digest(latest)
        groups[base]={"latest":str(latest),"sha256":sha,"count":len(candidates),
            "status":"KNOWN_PREVIOUS_WALK_FAILURE" if sha==FAILED_LOCAL_SHA else "UNVERIFIED_LOCAL_CANDIDATE",
            "config_files":[str(Path(base)/"params"/n) for n in ("env.yaml","agent.yaml") if (Path(base)/"params"/n).is_file()]}
    return {"scope":"local filename inventory, no model loading or capability claim",
            "public_pretrained":"NOT_ACQUIRED","runs":list(groups.values()),
            "automatic_training":False,"formal_status":"NOT_VERIFIED","purchase":"HOLD"}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode",choices=["inventory","eval","train","distill"],default="inventory")
    p.add_argument("--scan",type=Path,default=Path.home()/"baekgu_runs")
    p.add_argument("--source",type=Path)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--task",choices=["flat","rough","student"],default="flat")
    p.add_argument("--checkpoint",type=Path)
    p.add_argument("--teacher-report",type=Path)
    p.add_argument("--allow-training",action="store_true")
    p.add_argument("--iterations",type=int)
    p.add_argument("--num-envs",type=int,default=512)
    p.add_argument("--gui",action="store_true")
    a=p.parse_args()
    out=a.out.resolve()
    if out.exists() or out==ROOT or ROOT in out.parents: p.error("New external output required")
    if a.mode=="inventory":
        if not a.scan.is_dir(): p.error("Scan root missing")
        data=inventory(a.scan.resolve())
        out.mkdir(parents=True)
        (out/"inventory.json").write_text(json.dumps(data,indent=2))
        print(json.dumps(data,indent=2),flush=True)
        print("RESULT_PATH",out,flush=True)
        return 0
    if a.source is None: p.error("Existing verified color asset run required")
    lab=a.lab.resolve(); source=a.source.resolve(); assets=source/"assets"
    if not (lab/"isaaclab.sh").is_file(): p.error("Isaac Lab missing")
    if not all((assets/n/(n+".usd")).is_file() for n in NAMES): p.error("Missing colored USD")
    prep=json.loads((source/"prepare.json").read_text())
    prior=json.loads((source/"joints"/"summary.json").read_text())
    identity=assets_identity(assets)
    if set(prep)!=set(NAMES) or not all(clean(x) for x in prep.values()) or prior.get("status")!="PASS" or prior.get("mode")!="joints" or prior["identity"]["assets"]!=identity:
        p.error("Existing asset identity and conversion/joint evidence required")
    if a.mode in ("eval","distill"):
        if not a.checkpoint or not a.checkpoint.is_file() or a.checkpoint.suffix!=".pt": p.error("Explicit trusted local .pt required")
        checkpoint=a.checkpoint.resolve()
        sha=digest(checkpoint)
        if sha==FAILED_LOCAL_SHA: p.error("This exact checkpoint already failed walking; no repeat evaluation/distillation")
    if a.mode in ("train","distill"):
        if not a.allow_training or a.iterations is None or not 1<=a.iterations<=1500 or not 1<=a.num_envs<=1024 or a.gui:
            p.error("Training requires explicit --allow-training, --iterations and headless mode")
    if a.mode=="train" and (a.task=="student" or a.checkpoint or a.teacher_report): p.error("Fresh flat/rough PPO only; student uses distill")
    if a.mode=="distill":
        if a.task!="flat" or not a.teacher_report: p.error("Distillation requires flat teacher and STEP05 report")
        report=a.teacher_report.resolve()
        teacher_gate(json.loads(report.read_text()),checkpoint,assets)
        execution=json.loads((report.parent.parent/"execution.json").read_text())
        if not clean(execution) or execution.get("policy_screen")!="PASS" or execution.get("report_sha256")!=digest(report):
            p.error("Teacher replay supervisor evidence missing or mismatched")
    if a.mode=="eval" and (a.allow_training or a.iterations or a.teacher_report): p.error("Replay cannot train")
    lockdir=Path.home()/".cache/baekgu"; lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: p.error("Another BAEKGU simulation running")
        known={"train.py","play.py","distill.py","train_forward_trio.py","play_original_trio.py","play_original_isaac.py","train_step05_policy.py","trio_stage2.py","trio_ros_sidecar.py","replay_legacy_yertle.py","isaac-sim","isaac-sim.sh","convert_urdf.py"}
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except OSError: continue
            if any(Path(os.fsdecode(x)).name in known for x in args): p.error("Close existing simulation PID "+proc.name)
        out.mkdir(parents=True)
        dest=out/"policy"
        cmd=["bash",str(lab/"isaaclab.sh"),"-p"]
        if a.mode=="eval":
            marker=dest/"summary.json"
            cmd += [str(HERE/"play_original_trio.py"),"--checkpoint",str(checkpoint),"--assets",str(assets),
                    "--out",str(dest),"--policy-task",a.task,"--steps","600","--speed",".15"]
            if not a.gui: cmd+=["--headless"]
        else:
            marker=dest/"training.json"
            cmd += [str(HERE/"train_step05_policy.py"),"--assets",str(assets),"--out",str(dest),
                    "--task","student" if a.mode=="distill" else a.task,"--num_envs",str(a.num_envs),
                    "--iterations",str(a.iterations),"--allow-training","--headless"]
            if a.mode=="distill": cmd += ["--teacher",str(checkpoint),"--teacher-report",str(report)]
        rec=run_child(cmd,lab,out/"policy.log",600 if a.mode=="eval" else 7200,marker,60)
        rec.update(mode=a.mode,policy_screen="INCOMPLETE",formal_status="NOT_VERIFIED",purchase="HOLD",
                   control_authority="RL isolated replay/training; existing ROS/keyboard unchanged")
        try:
            data=json.loads(marker.read_text())
            same=data.get("asset_identity")==identity and assets_identity(assets)==identity
            if a.mode=="eval":
                from trio_smooth_metrics import assess,sustained_failures
                valid=(same and data.get("checkpoint_sha256")==sha==digest(checkpoint) and data.get("policy_task")==a.task and data.get("step05_profile")==PROFILE
                       and data.get("profile")=="raw" and data.get("expected_steps")==600 and data.get("requested_forward_m_s")==.15 and data.get("sampled_action_shape")==[3,12])
                if valid:
                    rec["policy_screen"]="PASS" if data.get("development_screen")=="PASS" and not assess(data) and not sustained_failures(data) and a.task!="rough" else "FAIL"
            else:
                final=dest/"final.pt"
                if same and data.get("checkpoint_sha256")==digest(final) and data.get("status")=="TRAINED_NOT_EVALUATED":
                    rec["policy_screen"]="TRAINED_NOT_EVALUATED"
            rec["report_sha256"]=digest(marker)
        except (OSError,ValueError,KeyError,TypeError): pass
        rec["development_status"]="PASS" if clean(rec) and rec["policy_screen"]=="PASS" else "BLOCKED"
        (out/"execution.json").write_text(json.dumps(rec,indent=2))
        print(json.dumps(rec,indent=2),flush=True)
        print("RESULT_PATH",out,flush=True)
        return 0 if clean(rec) and rec["policy_screen"] in ("PASS","TRAINED_NOT_EVALUATED") else 1

if __name__=="__main__": raise SystemExit(main())
