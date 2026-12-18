"""Train and screen forward-only candidate checkpoints; no formal certification."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
from run_trio_stage2 import run_child, clean
from trio_smooth_metrics import NAMES, assess, sustained_failures

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
def digest(path): return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--previous",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--num_envs",type=int,default=512)
    p.add_argument("--iterations",type=int,default=600)
    a=p.parse_args()
    old=json.loads(a.previous.read_text())
    checkpoint=Path(old["checkpoint"]).resolve()
    if digest(checkpoint)!=old["checkpoint_sha256"]: p.error("Checkpoint hash mismatch")
    paths=[Path(x).resolve() for x in old["assets"]]
    assets=paths[0].parent.parent
    if paths!=[(assets/n/(n+".usd")).resolve() for n in NAMES] or not all(x.is_file() for x in paths):
        p.error("Three existing colored USDs required")
    lab=a.lab.resolve()
    out=a.out.resolve()
    if out.exists() or out==ROOT or ROOT in out.parents or not (lab/"isaaclab.sh").is_file():
        p.error("New external run directory and existing Isaac Lab required")
    lockdir=Path.home()/".cache/baekgu"
    lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: p.error("Another BAEKGU simulation running")
        known={"train.py","play.py","play_original_trio.py","train_forward_trio.py","trio_stage2.py","isaac-sim","isaac-sim.sh","convert_urdf.py"}
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except OSError: continue
            if any(Path(os.fsdecode(x)).name in known for x in args): p.error("Close existing simulation PID "+proc.name)
        out.mkdir(parents=True)
        launcher=["bash",str(lab/"isaaclab.sh"),"-p"]
        train=out/"train"
        rec=run_child(launcher+[str(HERE/"train_forward_trio.py"),"--checkpoint",str(checkpoint),
            "--usd",str(paths[0]),"--out",str(train),"--num_envs",str(a.num_envs),"--max_iterations",str(a.iterations),"--headless"],
            lab,out/"train.log",7200)
        (out/"train_execution.json").write_text(json.dumps(rec,indent=2))
        if not clean(rec): return 1
        try:
            training=json.loads((train/"training.json").read_text())
            final=train/"forward_final.pt"
            if training["status"]!="TRAINING_COMPLETED" or training["checkpoint_sha256"]!=digest(final) or training["parent_sha256"]!=digest(checkpoint):
                raise ValueError("Training evidence mismatch")
        except (OSError,ValueError,KeyError) as e:
            print("Training incomplete:",e,flush=True); return 1
        # Include earlier checkpoints to avoid blindly using the final iteration.
        numbered=sorted(train.glob("model_*.pt"),key=lambda x:int(x.stem.split("_")[-1]))
        numbered=[x for x in numbered if int(x.stem.split("_")[-1])>=100]
        candidates=list(dict.fromkeys(([numbered[len(numbered)//3],numbered[2*len(numbered)//3]] if numbered else [])+[final]))
        report={"training":training,"candidates":{},"selected":None,"formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        def trial(model,name,headless):
            dest=out/name
            rec=run_child(launcher+[str(HERE/"play_original_trio.py"),"--checkpoint",str(model),"--assets",str(assets),
                "--out",str(dest),"--speed","0.15","--steps","600","--profile","raw","--physics-config","forward_v1"]
                +(["--headless"] if headless else []),lab,out/(name+".log"),240)
            summary=None
            errors=[]
            try:
                summary=json.loads((dest/"summary.json").read_text())
                if summary["checkpoint_sha256"]!=digest(model) or summary["assets"]!=[str(x) for x in paths] or summary["physics_config"]!="forward_v1":
                    raise ValueError("Evidence identity mismatch")
                errors=assess(summary)+sustained_failures(summary)
            except (OSError,ValueError,KeyError,TypeError) as e:
                errors=["Incomplete/invalid replay: "+str(e)]
            if not clean(rec): errors.append("Process exit not clean")
            return {"checkpoint":str(model),"execution":rec,"failures":errors,"summary":summary}
        for model in candidates:
            print("EVALUATE",model.name,flush=True)
            result=trial(model,"eval_"+model.stem,True)
            report["candidates"][model.name]=result
            if not clean(result["execution"]): break
        eligible=[x for x in report["candidates"].values() if not x["failures"]]
        if len(report["candidates"])==len(candidates) and eligible and all(clean(x["execution"]) for x in report["candidates"].values()):
            best=min(eligible,key=lambda x:max(r["joint_accel_rms_rad_s2"] for r in x["summary"]["robots"].values()))
            report["selected"]=best["checkpoint"]
        (out/"comparison.json").write_text(json.dumps(report,indent=2,allow_nan=False))
        print("REPORT",out/"comparison.json",flush=True)
        print("SELECTED",report["selected"],flush=True)
        if report["selected"] is None: return 1
        result=trial(Path(report["selected"]),"gui",False)
        (out/"gui_execution.json").write_text(json.dumps(result,indent=2,allow_nan=False))
        return 0 if not result["failures"] else 1

if __name__=="__main__":
    raise SystemExit(main())
