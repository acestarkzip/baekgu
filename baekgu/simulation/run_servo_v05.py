"""Linux supervisor; run with system Python, not Kit."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--usd",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--prior",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--variant",choices=["control","solver","landing","pose"],default="solver")
    a=p.parse_args()
    usd=a.usd.resolve()
    out=a.out.resolve()
    root=Path(__file__).resolve().parents[2]
    if root==out or root in out.parents or out.exists():
        p.error("New external output required")
    digest=hashlib.sha256(usd.read_bytes()).hexdigest()
    prior=json.loads(a.prior.read_text())
    if not (prior["status"]=="PASS" and prior["profile"]=="baseline" and prior["mode"]=="joints" and prior["controller"]=="implicit" and prior["samples"]==2280 and prior["usd_sha256"]==digest and len(prior["joint_results"])==12 and all(x["status"]=="PASS" for x in prior["joint_results"])):
        p.error("Prior joint evidence mismatch")
    lockdir=Path.home()/".cache/baekgu"
    lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except (OSError,PermissionError): continue
            if any(Path(os.fsdecode(x)).name in {"servo_screen_v03.py","servo_screen_v04.py","servo_screen_v041.py","servo_screen_v05.py"} for x in args):
                p.error("Existing servo process: "+proc.name)
        out.mkdir(parents=True)
        result=out/"baseline_stand_implicit"
        log=out/"stand.log"
        cmd=["bash",str(a.lab.resolve()/"isaaclab.sh"),"-p",str(Path(__file__).with_name("servo_screen_v05.py")),"--usd",str(usd),"--out",str(result),"--motor","baseline","--mode","stand","--controller","implicit","--variant",a.variant,"--headless"]
        record={"physics":"NOT_RUN","shutdown":"UNKNOWN","purchase":"HOLD","variant":a.variant,"contact_telemetry":"UNVERIFIED","physical_drive_torque":"NOT_VERIFIED"}
        def group_exists(pid):
            try: os.killpg(pid,0); return True
            except ProcessLookupError: return False
        def cleanup(child):
            for sig,wait in [(signal.SIGCONT,0),(signal.SIGTERM,5),(signal.SIGKILL,3)]:
                try: os.killpg(child.pid,sig)
                except ProcessLookupError: break
                deadline=time.monotonic()+wait
                while time.monotonic()<deadline:
                    child.poll()
                    if not group_exists(child.pid): break
                    time.sleep(.1)
                if not group_exists(child.pid): break
            child.poll()
        with log.open("xb") as f, log.open("rb") as reader:
            child=subprocess.Popen(cmd,cwd=a.lab,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            start=time.monotonic()
            completed=None
            try:
                while True:
                    data=reader.read()
                    if data: print(data.decode(errors="replace"),end="",flush=True)
                    if (result/"summary.json").exists() and completed is None:
                        completed=time.monotonic()
                        print("RESULT_SAVED; allowing 20s for shutdown",flush=True)
                    if child.poll() is not None:
                        record["shutdown"]="PROCESS_EXITED"
                        break
                    if completed is not None and time.monotonic()-completed>20:
                        record["shutdown"]="CLOSE_TIMEOUT_CLEANUP"
                        break
                    if time.monotonic()-start>300:
                        record["shutdown"]="RUN_TIMEOUT_CLEANUP"
                        break
                    time.sleep(.25)
            except KeyboardInterrupt:
                record["shutdown"]="INTERRUPTED"
            finally:
                if group_exists(child.pid):
                    if record["shutdown"]=="PROCESS_EXITED": record["shutdown"]="RESIDUAL_GROUP_CLEANUP"
                    cleanup(child)
                record["group_remaining"]=group_exists(child.pid)
                record["exit_code"]=child.poll()
                data=reader.read()
                if data: print(data.decode(errors="replace"),end="",flush=True)
        record["close_returned"]="APP_CLOSE_RETURNED" in log.read_text(errors="replace")
        try:
            d=json.loads((result/"summary.json").read_text())
            valid=(d["profile"]=="baseline" and d["mode"]=="stand" and d["controller"]=="implicit" and d["usd_sha256"]==digest and d["variant"]==a.variant)
            record["physics"]="PASS" if valid and d["status"]=="PASS" and d["samples"]==3600 else "FAIL"
            record["contact_telemetry"]=d.get("contacts","UNVERIFIED")
            record["projected_effort_status"]=d.get("projected_effort_status","UNVERIFIED")
        except (OSError,ValueError,KeyError):
            record["physics"]="INCOMPLETE"
        (out/"execution.json").write_text(json.dumps(record,indent=2)+"\n")
        print(json.dumps(record,indent=2))
        return 0 if record["physics"]=="PASS" and record["shutdown"]=="PROCESS_EXITED" and record["close_returned"] and record["exit_code"]==0 and not record["group_remaining"] else 1
if __name__=="__main__":
    raise SystemExit(main())
