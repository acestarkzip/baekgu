"""Compare original PPO replay candidates using the same checkpoint and color assets."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
from run_trio_stage2 import run_child, clean
from trio_smooth_metrics import PROFILES, NAMES, assess, select

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--previous",type=Path,required=True,help="Existing colored preview summary.json")
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--steps",type=int,default=600)
    a=p.parse_args()
    old=json.loads(a.previous.read_text())
    checkpoint=Path(old["checkpoint"]).resolve()
    if hashlib.sha256(checkpoint.read_bytes()).hexdigest()!=old["checkpoint_sha256"]:
        p.error("Checkpoint changed")
    paths=[Path(x).resolve() for x in old["assets"]]
    assets=paths[0].parent.parent
    if paths!=[(assets/n/(n+".usd")).resolve() for n in NAMES] or not all(x.is_file() for x in paths):
        p.error("Missing or mismatched color assets")
    lab=a.lab.resolve()
    out=a.out.resolve()
    if out.exists() or out==ROOT or ROOT in out.parents or not (lab/"isaaclab.sh").is_file():
        p.error("New external output and installed Isaac Lab required")
    lockdir=Path.home()/".cache/baekgu"
    lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: p.error("Another BAEKGU simulation is running")
        known={"play_original_trio.py","trio_stage2.py","servo_screen_v05.py","servo_screen_v041.py","isaac-sim","isaac-sim.sh","train.py","play.py","convert_urdf.py"}
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except OSError: continue
            if any(Path(os.fsdecode(x)).name in known for x in args):
                p.error("Close existing simulation PID "+proc.name)
        out.mkdir(parents=True)
        results={}
        evidence={}
        cmd=["bash",str(lab/"isaaclab.sh"),"-p",str(HERE/"play_original_trio.py"),
             "--checkpoint",str(checkpoint),"--assets",str(assets),"--speed","0.15","--steps",str(a.steps)]
        def trial(profile,name,headless):
            dest=out/name
            rec=run_child(cmd+["--profile",profile,"--out",str(dest)]+(["--headless"] if headless else []),
                          lab,out/(name+".log"),240)
            summary=None
            try:
                summary=json.loads((dest/"summary.json").read_text())
                if summary["checkpoint_sha256"]!=old["checkpoint_sha256"] or summary["assets"]!=[str(x) for x in paths] or summary["profile"]!=profile:
                    summary=None
            except (OSError,ValueError,KeyError): pass
            evidence[name]={"execution":rec,"screening_failures":assess(summary) if summary is not None else ["missing or mismatched summary"]}
            if summary is not None and clean(rec):
                return summary
            return None
        for profile in PROFILES:
            print("COMPARE",profile,flush=True)
            summary=trial(profile,profile,True)
            if summary is not None: results[profile]=summary
            if not clean(evidence[profile]["execution"]):
                print("Execution failed; stopping comparison",flush=True)
                break
        best=select(results) if len(evidence)==len(PROFILES) and all(clean(x["execution"]) for x in evidence.values()) else None
        report={"selected":best,"scope":"development only; sampled metrics, not qualification",
                "trials":evidence,"summaries":results,"formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        (out/"comparison.json").write_text(json.dumps(report,indent=2,allow_nan=False))
        print("COMPARISON_REPORT",out/"comparison.json",flush=True)
        print("SELECTED",best,flush=True)
        if best is None:
            print("No eligible gait; do not claim smooth walking. Inspect comparison.json.",flush=True)
            return 1
        print("Launching selected profile in GUI",flush=True)
        gui=trial(best,"gui",False)
        (out/"gui_execution.json").write_text(json.dumps(evidence["gui"],indent=2))
        return 0 if gui is not None and not assess(gui) else 1

if __name__=="__main__":
    raise SystemExit(main())
