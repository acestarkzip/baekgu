"""Start system ROS separately from Isaac Python; finalize both owned process groups."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from run_trio_stage2 import run_child, group_exists, clean, digest

HERE=Path(__file__).resolve().parent

def prepare_ros(setup):
    # Isaac Sim uses its bundled ROS libraries. Never source system ROS into
    # its Python environment (e.g. Jazzy on Ubuntu 24.04 uses Python 3.12).
    if os.environ.get("ROS_DISTRO") or any("/opt/ros/" in os.environ.get(k,"") for k in ("PYTHONPATH","LD_LIBRARY_PATH","AMENT_PREFIX_PATH")):
        raise ValueError("Use an unsourced terminal for Isaac; system ROS is sourced only in the sidecar")
    if setup is None:
        candidates=[Path("/opt/ros")/d/"setup.bash" for d in ("jazzy","humble")]
        setup=next((x for x in candidates if x.is_file()),None)
    if setup is None or not setup.is_file():
        raise ValueError("ROS 2 Jazzy/Humble setup.bash not found; no automatic installation")
    setup=setup.resolve()
    if setup.parent.name not in ("jazzy","humble"):
        raise ValueError("This smoke supports system Jazzy or Humble")
    os.environ.update(ROS_DOMAIN_ID="76",ROS_LOCALHOST_ONLY="1",RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    os.environ.pop("ROS_DISCOVERY_SERVER",None)
    os.environ.pop("ROS_STATIC_PEERS",None)
    # Use same local discovery policy for Jazzy. No external robot transports.
    if setup.parent.name=="jazzy": os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"]="LOCALHOST"
    else: os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE",None)
    command=["bash","-c",'source "$1" || exit; shift; exec "$@"',"ros",str(setup)]
    subprocess.run(command+["/usr/bin/python3","-c",
        "import rclpy, yaml; from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster; from nav_msgs.msg import Odometry; from tf2_msgs.msg import TFMessage; import rosbag2_py"],
        check=True,timeout=30)
    subprocess.run(command+["ros2","bag","record","--help"],stdout=subprocess.DEVNULL,check=True,timeout=30)
    print("STEP03_ROS_PREFLIGHT_OK",setup,flush=True)
    return command

def stop_group(child):
    # Signal only the sidecar first so its recorder can finalize metadata.
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try: child.wait(timeout=35)
        except subprocess.TimeoutExpired: pass
    if group_exists(child.pid):
        for sig in (signal.SIGTERM,signal.SIGKILL):
            try: os.killpg(child.pid,sig)
            except ProcessLookupError: break
            end=time.monotonic()+3
            while time.monotonic()<end:
                child.poll()
                if not group_exists(child.pid): break
                time.sleep(.1)
            if not group_exists(child.pid): break
        return False
    return child.poll()==0

def supervised_ros(command,sim_cmd,lab,out,manual=False):
    result={"shutdown":"NOT_STARTED","exit_code":None,"group_remaining":False}
    with tempfile.TemporaryDirectory(prefix="bqros_",dir="/tmp") as ipc:
        args=command+["/usr/bin/python3",str(HERE/"trio_ros_sidecar.py"),"--ipc-dir",ipc,"--out",str(out)]
        if manual: args+=["--manual"]
        with (out/"ros_sidecar.log").open("xb") as log:
            child=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                end=time.monotonic()+30
                while not (Path(ipc)/"ready").is_file():
                    if child.poll() is not None or time.monotonic()>end:
                        raise RuntimeError("ROS sidecar did not start; see ros_sidecar.log")
                    time.sleep(.1)
                print("STEP03_ROS_READY; launching Isaac",flush=True)
                result=run_child(sim_cmd+["--ipc-dir",ipc],lab,out/"preview.log",600,out/"preview"/"summary.json",60)
            finally:
                # run_child restores SIGINT handler; protect recorder cleanup.
                old=signal.signal(signal.SIGINT,signal.SIG_IGN)
                try: sidecar_ok=stop_group(child)
                finally: signal.signal(signal.SIGINT,old)
        print((out/"ros_sidecar.log").read_text(errors="replace"),flush=True)
        result["ros_sidecar_exit_code"]=child.poll()
        result["ros_group_remaining"]=group_exists(child.pid)
        result["ros_sidecar_clean"]=sidecar_ok
        try:
            s=json.loads((out/"ros_summary.json").read_text())
            result["ros_status"]=s["status"]
            result["ros_summary_sha256"]=digest(out/"ros_summary.json")
        except (OSError,ValueError,KeyError): result["ros_status"]="INCOMPLETE"
    return result
