"""Supervise the Isaac original-waveform preview using existing verified USD files."""
import argparse
import fcntl
import json
import os
from pathlib import Path
from run_trio_stage2 import run_child,clean,digest,NAMES
from yertle_isaac_ik import self_test

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--lab",type=Path,default=Path.home()/"nvidia_dli/IsaacLab")
    p.add_argument("--seconds",type=int,default=15)
    p.add_argument("--view",choices=["front","side","diagonal"],default="front")
    p.add_argument("--headless",action="store_true")
    p.add_argument("--control",choices=["auto","keyboard","ros"],default="auto")
    p.add_argument("--ros-setup",type=Path)
    p.add_argument("--ros-manual",action="store_true")
    p.add_argument("--ros-joy",choices=["synthetic","gamepad"])
    a=p.parse_args()
    if a.control!="ros" and (a.ros_setup or a.ros_manual or a.ros_joy): p.error("ROS options require --control ros")
    if a.ros_manual and a.ros_joy: p.error("Choose manual Twist or Joy, not both")
    if a.ros_joy=="synthetic" and a.seconds<45: p.error("Synthetic Joy test requires at least 45 seconds")
    if a.headless and a.control=="keyboard": p.error("Keyboard mode requires GUI")
    if not 5<=a.seconds<=(90 if a.control!="auto" else 30): p.error("Invalid preview duration")
    if a.control=="ros" and not a.ros_manual and a.seconds<30: p.error("Automatic ROS test requires at least 30 seconds")
    source=a.source.resolve(); out=a.out.resolve(); lab=a.lab.resolve()
    if out.exists() or out==ROOT or ROOT in out.parents or not (lab/"isaaclab.sh").is_file():
        p.error("New external output and existing Isaac Lab required")
    prep=json.loads((source/"prepare.json").read_text())
    prior=json.loads((source/"joints"/"summary.json").read_text())
    if set(prep)!=set(NAMES) or not all(clean(x) for x in prep.values()) or prior["status"]!="PASS" or prior["mode"]!="joints":
        p.error("Existing successful conversion and joint physics evidence required; not formal certification")
    assets=source/"assets"
    actual={}
    for n in NAMES:
        folder=assets/n
        if not (folder/(n+".usd")).is_file(): p.error("Missing "+n)
        actual[n]={str(f.relative_to(folder)):digest(f) for f in sorted(folder.rglob("*")) if f.is_file()}
    if actual!=prior["identity"]["assets"]: p.error("USD dependency hash mismatch")
    self_test()
    lockdir=Path.home()/".cache/baekgu"; lockdir.mkdir(parents=True,exist_ok=True)
    with (lockdir/"servo.lock").open("a") as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: p.error("Another BAEKGU simulation running")
        known={"train.py","play.py","train_forward_trio.py","play_original_trio.py","play_original_isaac.py","trio_stage2.py","replay_legacy_yertle.py","trio_ros_sidecar.py","isaac-sim","isaac-sim.sh","convert_urdf.py"}
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit(): continue
            try: args=(proc/"cmdline").read_bytes().split(b"\0")
            except OSError: continue
            if any(Path(os.fsdecode(x)).name in known for x in args): p.error("Close existing simulation PID "+proc.name)
        if a.control=="ros":
            from trio_ros_launch import prepare_ros, supervised_ros
            try: ros_command=prepare_ros(a.ros_setup)
            except (ValueError,OSError) as e: p.error(str(e))
        out.mkdir(parents=True)
        dest=out/"preview"
        cmd=["bash",str(lab/"isaaclab.sh"),"-p",str(HERE/"play_original_isaac.py"),
             "--assets",str(assets),"--out",str(dest),"--seconds",str(a.seconds),"--view",a.view,"--control",a.control]
        if a.headless: cmd+=["--headless"]
        if a.control=="ros":
            rec=supervised_ros(ros_command,cmd,lab,out,a.ros_manual,a.ros_joy)
        else:
            rec=run_child(cmd,lab,out/"preview.log",600 if a.control=="keyboard" else 300,dest/"summary.json",60)
        rec["physics"]="INCOMPLETE"
        try:
            s=json.loads((dest/"summary.json").read_text())
            if s["assets"]==actual and s.get("control")==a.control and s["status"] in ("PASS","FAIL"):
                rec["physics"]=s["status"]
                rec["summary_sha256"]=digest(dest/"summary.json")
        except (OSError,ValueError,KeyError): pass
        rec["development_status"]="PASS" if clean(rec) and rec["physics"]=="PASS" else "BLOCKED"
        rec["screen_type"]="ros_dds_and_physics_smoke" if a.control=="ros" else ("interactive_bounded_smoke_not_direction_validation" if a.control=="keyboard" else "forward_preview")
        if a.control=="ros" and (rec.get("ros_status")!="PASS" or not rec.get("ros_sidecar_clean") or rec.get("ros_group_remaining")):
            rec["development_status"]="BLOCKED"
        if a.ros_joy:
            rec["screen_type"]="step04_joy_dds_physics_smoke"
            if rec.get("joy_mode")!=a.ros_joy or not rec.get("joy_pass"): rec["development_status"]="BLOCKED"
        rec["formal_status"]="NOT_VERIFIED"
        rec["purchase"]="HOLD"
        (out/"execution.json").write_text(json.dumps(rec,indent=2))
        print(json.dumps(rec,indent=2),flush=True)
        print("RESULT_PATH",out,flush=True)
        return 0 if rec["development_status"]=="PASS" else 1

if __name__=="__main__": raise SystemExit(main())
