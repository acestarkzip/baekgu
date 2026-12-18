"""Linux system-Python supervisor. Exclusive servo lock and process-group cleanup."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
NAMES=("baekgu","hwanggu","heukgu")
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def group_exists(pid):
    try: os.killpg(pid,0); return True
    except ProcessLookupError: return False

def run_child(cmd,cwd,log,deadline_s,summary=None,close_grace_s=120):
    # Keep subsequent Ctrl+C from interrupting process-group cleanup.
    interrupted=False
    def request_stop(signum, frame):
        nonlocal interrupted
        interrupted=True
    old_handler=signal.signal(signal.SIGINT,request_stop)
    try:
        return _run_child(cmd,cwd,log,deadline_s,summary,close_grace_s,lambda:interrupted)
    finally:
        signal.signal(signal.SIGINT,old_handler)

def _run_child(cmd,cwd,log,deadline_s,summary,close_grace_s,interrupted):
    record={"shutdown":"UNKNOWN"}
    with log.open("xb") as f, log.open("rb") as reader:
        child=subprocess.Popen(cmd,cwd=cwd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        start=time.monotonic()
        completed=None
        try:
            while True:
                data=reader.read()
                if data: print(data.decode(errors="replace"),end="",flush=True)
                if interrupted():
                    record["shutdown"]="INTERRUPTED"
                    print("INTERRUPTED; cleaning only this process group",flush=True)
                    break
                if child.poll() is not None:
                    record["shutdown"]="PROCESS_EXITED"; break
                if summary and summary.exists() and completed is None:
                    try:
                        if json.loads(summary.read_text())["status"] in ("PASS","FAIL"):
                            completed=time.monotonic()
                            print(f"RESULT_SAVED; allowing {close_grace_s}s for normal shutdown",flush=True)
                    except (OSError,ValueError,KeyError): pass
                if completed is not None and time.monotonic()-completed>close_grace_s:
                    record["shutdown"]="CLOSE_TIMEOUT_CLEANUP"; break
                if time.monotonic()-start>deadline_s:
                    record["shutdown"]="RUN_TIMEOUT_CLEANUP"; break
                time.sleep(.25)
        except KeyboardInterrupt:
            record["shutdown"]="INTERRUPTED"
        finally:
            if group_exists(child.pid):
                if record["shutdown"]=="PROCESS_EXITED": record["shutdown"]="RESIDUAL_GROUP_CLEANUP"
                for sig,wait in ((signal.SIGCONT,0),(signal.SIGTERM,5),(signal.SIGKILL,3)):
                    try: os.killpg(child.pid,sig)
                    except ProcessLookupError: break
                    end=time.monotonic()+wait
                    while time.monotonic()<end:
                        child.poll()
                        if not group_exists(child.pid): break
                        time.sleep(.1)
                    if not group_exists(child.pid): break
            record.update(group_remaining=group_exists(child.pid),exit_code=child.poll(),
                          close_grace_s=close_grace_s,wall_seconds=round(time.monotonic()-start,2))
            data=reader.read()
            if data: print(data.decode(errors="replace"),end="",flush=True)
    return record

def clean(record):
    return record["shutdown"]=="PROCESS_EXITED" and record["exit_code"]==0 and not record["group_remaining"]

def diagnostic_pass(record):
    return (record.get("shutdown_policy")=="diagnostic_fast" and record.get("physics")=="PASS"
            and clean(record) and record.get("physics_completed_before_close") is True
            and record.get("fast_shutdown_requested") is True)

def prior_error(run, previous, variant, diagnostic_fast=False):
    """Reject incomplete evidence before launching Kit or creating stage output."""
    folder=run/previous
    for name in ("summary.json","execution.json"):
        if not (folder/name).is_file():
            return f"Missing {folder/name}; previous stage incomplete. Preserve evidence and use a new run."
    try:
        summary=json.loads((folder/"summary.json").read_text())
        execution=json.loads((folder/"execution.json").read_text())
        expected={"joints":1,"stand":10,"balance":4}[previous]
        gate_ok=(execution.get("status")=="BLOCKED" and execution.get("diagnostic_status")=="PASS" and diagnostic_pass(execution)) if diagnostic_fast else (execution["status"]=="PASS" and execution["physics"]=="PASS" and clean(execution) and execution["close_returned"] is True)
        if not (summary["mode"]==previous and summary["status"]=="PASS"
                and summary["identity"]["variant"]==variant
                and summary["completed_cases"]==expected and summary["expected_cases"]==expected
                and gate_ok
                and summary["identity"].get("shutdown_policy","full")==("diagnostic_fast" if diagnostic_fast else "full")
                and execution["summary_sha256"]==digest(folder/"summary.json")):
            return f"{previous}: evidence not PASS or variant/hash mismatch; do not advance."
    except (OSError, ValueError, KeyError, TypeError):
        return f"{previous}: invalid evidence; preserve files and use a new run."
    return None

def reuse_prepared(source, dest):
    """Reuse exact original asset paths, never copy or promote prior physics results."""
    source=source.resolve()
    if dest.exists() or source==dest or source in dest.parents:
        raise ValueError("New independent run directory required")
    prep=json.loads((source/"prepare.json").read_text())
    summary=json.loads((source/"joints"/"summary.json").read_text())
    if set(prep)!=set(NAMES) or not all(clean(x) for x in prep.values()):
        raise ValueError("Source conversion not verified")
    if summary["mode"]!="joints" or summary["status"]!="PASS":
        raise ValueError("Source joint physics evidence not PASS")
    expected=summary["identity"]["assets"]
    actual={}
    for n in NAMES:
        folder=source/"assets"/n
        if not (folder/f"{n}.usd").is_file():
            raise ValueError(f"Missing {n} USD")
        actual[n]={str(f.relative_to(folder)):digest(f)
                   for f in sorted(folder.rglob("*")) if f.is_file()}
    if actual!=expected:
        raise ValueError("Source asset hash mismatch")
    dest.mkdir(parents=True,exist_ok=False)
    (dest/"assets").symlink_to((source/"assets").resolve(),target_is_directory=True)
    (dest/"prepare.json").write_text(json.dumps(prep,indent=2))
    (dest/"reuse.json").write_text(json.dumps({"source":str(source),
        "source_prepare_sha256":digest(source/"prepare.json"),
        "source_joint_summary_sha256":digest(source/"joints"/"summary.json"),
        "assets":actual,"prior_physics_promoted":False},indent=2))
    print("TRIO_PREPARE PASS (verified asset reuse only)",flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("stage",choices=["prepare","close_probe","joints","stand","balance","gait"])
    p.add_argument("--run",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--variant",choices=["control","solver"],default="control")
    p.add_argument("--trials",type=int,choices=[1,10],default=10)
    p.add_argument("--headless",action="store_true")
    p.add_argument("--diagnostic-fast",action="store_true",help="Separate development lane; formal certification remains BLOCKED")
    p.add_argument("--reuse-prepared",type=Path,help="prepare only: reuse hashed assets from previous joint physics PASS")
    p.add_argument("--close-grace",type=int,choices=[20,60,120,180],default=120)
    a=p.parse_args()
    if a.reuse_prepared and a.stage!="prepare": p.error("--reuse-prepared only applies to prepare")
    run=a.run.resolve(); lab=a.lab.resolve()
    if ROOT==run or ROOT in run.parents or not (lab/"isaaclab.sh").is_file():
        p.error("External run dir and existing Isaac Lab required")
    lockdir=Path.home()/".cache/baekgu"; lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: p.error("Another BAEKGU servo/TRIO supervisor is running")
        known={"servo_screen_v03.py","servo_screen_v04.py","servo_screen_v041.py","servo_screen_v05.py",
               "trio_stage2.py","g01_smoke.py","g01_contact_gait.py","trio_preview.py","convert_urdf.py","isaac-sim.sh","isaac-sim"}
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except OSError: continue
            if any(Path(os.fsdecode(x)).name in known for x in args):
                p.error("Existing known simulation process "+proc.name+"; close it normally")
        launcher=["bash",str(lab/"isaaclab.sh"),"-p"]
        if a.stage=="prepare":
            if run.exists(): p.error(f"Run already exists: {run}; choose a new run path")
            if a.reuse_prepared:
                try: reuse_prepared(a.reuse_prepared,run)
                except (OSError,ValueError,KeyError,TypeError) as exc: p.error(str(exc))
                return 0
            run.mkdir(parents=True,exist_ok=False)
            models=run/"models"; assets=run/"assets"; assets.mkdir()
            r=subprocess.run([sys.executable,str(HERE/"generate_colors.py"),"--color","all","--out",str(models)],check=True)
            records={}
            for n in NAMES:
                dest=assets/n; dest.mkdir()
                cmd=launcher+["scripts/tools/convert_urdf.py",str(models/f"{n}.urdf"),str(dest/f"{n}.usd"),
                    "--joint-stiffness","100.0","--joint-damping","1.0","--joint-target-type","position","--headless"]
                rec=run_child(cmd,lab,run/f"convert_{n}.log",300)
                records[n]=rec
                (run/"prepare.json").write_text(json.dumps(records,indent=2))
                if not clean(rec) or not (dest/f"{n}.usd").is_file():
                    raise SystemExit("Conversion incomplete; use a new run directory")
            print("TRIO_PREPARE PASS (conversion only)",flush=True)
            return 0
        if not run.is_dir(): p.error("Run prepare first")
        try: prep=json.loads((run/"prepare.json").read_text())
        except (OSError,ValueError): p.error("Preparation evidence missing or invalid; choose a new run")
        if set(prep)!=set(NAMES) or not all(clean(x) for x in prep.values()):
            p.error("Preparation incomplete")
        # Each attempt is immutable; retry in a fresh run directory.
        out=run/a.stage
        if out.exists() or (run/f"{a.stage}.log").exists(): p.error("Stage already attempted; use new run directory")
        prev={"stand":"joints","balance":"stand","gait":"balance"}.get(a.stage)
        if prev:
            error=prior_error(run,prev,a.variant,a.diagnostic_fast)
            if error: p.error(error)
        cmd=launcher+[str(HERE/"trio_stage2.py"),"--assets",str(run/"assets"),"--out",str(out),
                      "--mode",a.stage,"--variant",a.variant,"--trials",str(a.trials)]
        if prev: cmd+=["--prior",str(run/prev)]
        if a.headless: cmd+=["--headless"]
        if a.diagnostic_fast: cmd+=["--diagnostic-fast"]
        rec=run_child(cmd,lab,run/f"{a.stage}.log",1800,out/"summary.json",a.close_grace)
        out.mkdir(exist_ok=True)
        log_lines=(run/f"{a.stage}.log").read_text(errors="replace").splitlines()
        rec["close_returned"]="APP_CLOSE_RETURNED" in log_lines
        rec["shutdown_policy"]="diagnostic_fast" if a.diagnostic_fast else "full"
        rec["physics_completed_before_close"]="TRIO_PHYSICS_COMPLETED_BEFORE_CLOSE" in log_lines
        rec["fast_shutdown_requested"]="DIAGNOSTIC_FAST_SHUTDOWN_REQUESTED" in log_lines
        rec["physics"]="INCOMPLETE"
        try:
            summary=json.loads((out/"summary.json").read_text())
            rec["summary_sha256"]=digest(out/"summary.json")
            expected={"close_probe":1,"joints":1,"stand":a.trials,"balance":4,"gait":1}[a.stage]
            valid=summary["mode"]==a.stage and summary["identity"]["variant"]==a.variant and summary["completed_cases"]==expected and summary["expected_cases"]==expected and summary["identity"].get("shutdown_policy")==rec["shutdown_policy"]
            rec["physics"]="PASS" if valid and summary["status"]=="PASS" else "FAIL" if summary["status"]=="FAIL" else "INCOMPLETE"
        except (OSError,ValueError,KeyError): pass
        rec["status"]="PASS" if not a.diagnostic_fast and rec["physics"]=="PASS" and clean(rec) and rec["close_returned"] else "BLOCKED"
        rec["diagnostic_status"]=("PASS" if diagnostic_pass(rec) else "BLOCKED") if a.diagnostic_fast else "NOT_RUN"
        rec["purchase"]="HOLD"
        tmp=out/"execution.tmp"
        tmp.write_text(json.dumps(rec,indent=2))
        tmp.replace(out/"execution.json")
        print(json.dumps(rec,indent=2),flush=True)
        return 0 if (rec["diagnostic_status"]=="PASS" if a.diagnostic_fast else rec["status"]=="PASS") else 1

if __name__=="__main__":
    raise SystemExit(main())
