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

def native_ros_command(command,lab,sim_cmd):
    """Resolve the exact Isaac Python package before launching Kit.
    Configure only the Isaac child, not the system ROS recorder.
    """
    distro=Path(command[-1]).parent.name
    probe="""import importlib.util
from pathlib import Path
spec=importlib.util.find_spec("isaacsim")
if spec:
    for p in spec.submodule_search_locations or []:
        print("ISAAC_PACKAGE="+str(Path(p).resolve()))
    if spec.origin:
        print("ISAAC_PACKAGE="+str(Path(spec.origin).resolve().parent))
"""
    r=subprocess.run(["bash",str(lab/"isaaclab.sh"),"-p","-c",probe],
                     cwd=lab,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=60,check=True)
    roots=[Path(line.split("=",1)[1]) for line in r.stdout.splitlines() if line.startswith("ISAAC_PACKAGE=")]
    roots.append(lab/"_isaac_sim")
    candidates={str((root/"exts"/"isaacsim.ros2.bridge"/distro/"lib").resolve())
        for root in roots if (root/"exts"/"isaacsim.ros2.bridge"/distro/"lib"/"librmw_fastrtps_cpp.so").is_file()}
    if len(candidates)!=1:
        raise RuntimeError("Expected one Isaac Sim 5.1 bundled ROS library directory for "+distro+
            "; candidates="+repr(sorted(candidates))+"; Isaac roots="+repr([str(x) for x in roots]))
    lib=next(iter(candidates))
    # Explicit environment before Python/Kit starts (NVIDIA 5.1 install_ros).
    paths=[x for x in os.environ.get("LD_LIBRARY_PATH","").split(":") if x and x!=lib]
    if any("isaacsim.ros2.bridge" in x or "/opt/ros/" in x for x in paths):
        raise RuntimeError("Conflicting ROS library path in parent terminal")
    print("STEP03_NATIVE_ROS_ENV",distro,lib,flush=True)
    return ["env","ROS_DISTRO="+distro,"RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
            "LD_LIBRARY_PATH="+":".join([*paths,lib])]+sim_cmd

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

def supervised_ros(command,sim_cmd,lab,out,manual=False,joy=None):
    result={"shutdown":"NOT_STARTED","exit_code":None,"group_remaining":False}
    sim_cmd=native_ros_command(command,lab,sim_cmd)
    with tempfile.TemporaryDirectory(prefix="bqros_",dir="/tmp") as ipc:
        args=command+["/usr/bin/python3",str(HERE/"trio_ros_sidecar.py"),"--ipc-dir",ipc,"--out",str(out)]
        if manual: args+=["--manual"]
        if joy is not None: args+=["--joy",joy]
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
            if joy is not None:
                report=s.get("joy") or {}
                result["joy_mode"]=report.get("mode")
                result["joy_pass"]=report.get("pass",False)
                result["hardware_gamepad_verified"]=False
            result["ros_summary_sha256"]=digest(out/"ros_summary.json")
        except (OSError,ValueError,KeyError): result["ros_status"]="INCOMPLETE"
    return result
