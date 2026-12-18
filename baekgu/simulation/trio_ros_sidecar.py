"""System ROS 2 sidecar. DDS command input, ground-truth odometry/TF and recorded probe."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from trio_ros_ipc import ROBOTS, bind, drain, send, isolated

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ipc-dir",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--manual",action="store_true")
    p.add_argument("--joy",choices=["synthetic","gamepad"])
    a=p.parse_args()
    if a.manual and a.joy: p.error("Choose manual Twist or Joy, not both")
    isolated()
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
    import yaml
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node("baekgu_trio_ros_adapter")
    sock=bind(a.ipc_dir,"ros.sock")
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    joints={n:node.create_publisher(JointState,f"/{n}/joint_states",10) for n in ROBOTS}
    odom={n:node.create_publisher(Odometry,f"/{n}/odom",10) for n in ROBOTS}
    control={n:node.create_publisher(String,f"/{n}/control_state",10) for n in ROBOTS}
    tf=TransformBroadcaster(node)
    static=StaticTransformBroadcaster(node)
    static_msgs=[]
    for n in ROBOTS:
        t=TransformStamped()
        t.header.frame_id="world"; t.child_frame_id=n+"/odom"; t.transform.rotation.w=1.
        static_msgs.append(t)
    static.sendTransform(static_msgs)
    received={n:0 for n in ROBOTS}
    def callback(n,msg):
        vals=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]
        vals=[v if math.isfinite(v) else None for v in vals]
        # In Joy mode the local mapper is the sole expected Twist publisher.
        # Detect graph-visible conflicting writers and send a stop request.
        if a.joy and node.count_publishers(f"/{n}/cmd_vel")!=1:
            vals=[0.]*6
        received[n]+=1
        send(sock,a.ipc_dir,"sim.sock",{"robot":n,"values":vals,"stamp":time.monotonic()})
    subs=[node.create_subscription(Twist,f"/{n}/cmd_vel",lambda m,n=n:callback(n,m),qos) for n in ROBOTS]
    pubs={n:node.create_publisher(Twist,f"/{n}/cmd_vel",qos) for n in ROBOTS}
    joy=None
    if a.joy:
        from trio_joy_ros import JoyControl
        from trio_joy_router import JOY_TOPIC, STATE_TOPIC
        joy=JoyControl(node,pubs,qos,a.joy=="synthetic")
    evidence={"clock":0,"clock_last":-1.,"clock_monotonic":True,
              "joint_states":dict.fromkeys(ROBOTS,0),"joint_names_ok":dict.fromkeys(ROBOTS,False),
              "odom":dict.fromkeys(ROBOTS,0),"tf":dict.fromkeys(ROBOTS,0),"tf_static":dict.fromkeys(ROBOTS,0)}
    expected={l+"_"+j for l in ("lf","rf","lb","rb") for j in ("shoulder","thigh","shin")}
    def clock_cb(m):
        t=m.clock.sec+m.clock.nanosec/1e9
        if t+1e-8<evidence["clock_last"]: evidence["clock_monotonic"]=False
        evidence["clock_last"]=t; evidence["clock"]+=1
    def joint_cb(n,m):
        evidence["joint_states"][n]+=1
        evidence["joint_names_ok"][n]=(len(m.name)==12 and set(m.name)==expected and len(m.position)==12 and len(m.velocity)==12 and len(m.effort)==0 and all(math.isfinite(x) for x in (*m.position,*m.velocity)))
    def odom_cb(n,m):
        if m.header.frame_id==n+"/odom" and m.child_frame_id==n+"/base_link":
            evidence["odom"][n]+=1
    def tf_cb(m,static=False):
        for t in m.transforms:
            for n in ROBOTS:
                if (t.header.frame_id,t.child_frame_id)==(("world",n+"/odom") if static else (n+"/odom",n+"/base_link")):
                    evidence["tf_static" if static else "tf"][n]+=1
    subs.append(node.create_subscription(Clock,"/clock",clock_cb,qos_profile_sensor_data))
    for n in ROBOTS:
        subs.append(node.create_subscription(JointState,f"/{n}/joint_states",lambda m,n=n:joint_cb(n,m),qos_profile_sensor_data))
        subs.append(node.create_subscription(Odometry,f"/{n}/odom",lambda m,n=n:odom_cb(n,m),10))
    subs.append(node.create_subscription(TFMessage,"/tf",tf_cb,10))
    subs.append(node.create_subscription(TFMessage,"/tf_static",lambda m:tf_cb(m,True),
        QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)))
    def stamp(t):
        from builtin_interfaces.msg import Time
        ns=round(t*1e9)
        return Time(sec=ns//1000000000,nanosec=ns%1000000000)
    def publish(packet):
        ts=stamp(packet["sim_time"]); transforms=[]
        for n,d in packet["robots"].items():
            j=JointState()
            j.header.stamp=ts
            j.header.frame_id=n+"/base_link"
            j.name=d["joint_names"]
            j.position=d["joint_position"]
            j.velocity=d["joint_velocity"]
            if len(j.name)!=12 or set(j.name)!=expected or len(j.position)!=12 or len(j.velocity)!=12 or not all(math.isfinite(v) for v in (*j.position,*j.velocity)):
                raise RuntimeError(f"{n}: invalid live GPU joint data")
            # JointState permits empty effort when unavailable. Never fake force values.
            j.effort=[]
            joints[n].publish(j)
            m=Odometry(); m.header.stamp=ts; m.header.frame_id=n+"/odom"; m.child_frame_id=n+"/base_link"
            x,y,z=d["position"]; w,qx,qy,qz=d["quat_wxyz"]
            m.pose.pose.position.x=x; m.pose.pose.position.y=y; m.pose.pose.position.z=z
            m.pose.pose.orientation.w=w; m.pose.pose.orientation.x=qx; m.pose.pose.orientation.y=qy; m.pose.pose.orientation.z=qz
            m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z=d["linear_body"]
            m.twist.twist.angular.x,m.twist.twist.angular.y,m.twist.twist.angular.z=d["angular_body"]
            odom[n].publish(m)
            t=TransformStamped(); t.header=m.header; t.child_frame_id=m.child_frame_id
            t.transform.translation.x=x; t.transform.translation.y=y; t.transform.translation.z=z
            t.transform.rotation=m.pose.pose.orientation; transforms.append(t)
            status=String(); status.data=json.dumps({"sim_time":packet["sim_time"],"ground_truth":True,
                **{k:d[k] for k in ("command","request","motion","reason","received","rejected","expired")}},allow_nan=False)
            control[n].publish(status)
        tf.sendTransform(transforms)
    topics=["/clock","/tf","/tf_static"]+[f"/{n}/{t}" for n in ROBOTS for t in ("cmd_vel","joint_states","odom","control_state")]
    if joy is not None: topics += [JOY_TOPIC,STATE_TOPIC]
    bag_log=(a.out/"rosbag.log").open("xb")
    bag=subprocess.Popen(["ros2","bag","record","-o",str(a.out/"rosbag"),*topics],stdout=bag_log,stderr=subprocess.STDOUT)
    stop=False
    def finish(*_):
        nonlocal stop
        stop=True
    signal.signal(signal.SIGINT,finish); signal.signal(signal.SIGTERM,finish)
    phases=[]; phase=0; start=None; initial=None; settled=None; last=None; last_tx=0.; packets=0; latest_sim=0.; error=None
    try:
        (a.ipc_dir/"ready").write_text("READY")
        print("STEP03_ROS_READY domain=76; bag recording; "+("joy "+a.joy if joy is not None else ("manual" if a.manual else "automatic per-robot test")),flush=True)
        while not stop:
            if bag.poll() is not None: raise RuntimeError("rosbag record terminated early")
            rclpy.spin_once(node,timeout_sec=.01)
            for packet in drain(sock):
                if packet.get("kind")!="state": continue
                publish(packet); last=packet; packets+=1; latest_sim=packet["sim_time"]
            if joy is not None:
                joy.poll()
                ready=(evidence["clock"]>0 and all(evidence["joint_names_ok"].values()) and
                       all(evidence["odom"].values()) and all(evidence["tf"].values()) and all(evidence["tf_static"].values()))
                joy.advance_test(last,ready)
                continue
            if a.manual or last is None or phase>=3: continue
            now=time.monotonic()
            if start is None:
                ready=(evidence["clock"]>0 and all(evidence["joint_names_ok"].values()) and all(evidence["odom"].values()) and all(evidence["tf"].values()) and all(evidence["tf_static"].values()))
                if latest_sim<3. or not ready: continue
                start=latest_sim; settled=None
                initial={n:last["robots"][n]["position"][:2] for n in ROBOTS}
                n=ROBOTS[phase]
                print("STEP03_TEST_START",n,flush=True)
            n=ROBOTS[phase]; elapsed=latest_sim-start
            # Publish only to one robot. No explicit zero at phase end: exercise watchdog.
            if elapsed<4. and now-last_tx>=.1:
                msg=Twist(); msg.linear.x=.15; pubs[n].publish(msg); last_tx=now
            if 5.3<=elapsed<6. and settled is None:
                settled=last["robots"][n]["position"][:2]
            if elapsed>=6.:
                d=last["robots"]
                displacement={k:math.dist(initial[k],d[k]["position"][:2]) for k in ROBOTS}
                watch=d[n]["reason"]=="watchdog" and d[n]["expired"]>=1 and max(map(abs,d[n]["motion"]))<.02
                isolated_motion=displacement[n]>=.07 and all(displacement[k]<=.04 for k in ROBOTS if k!=n)
                drift=None if settled is None else math.dist(settled,d[n]["position"][:2])
                physical_stop=drift is not None and drift<=.025
                result={"robot":n,"displacement_m":displacement,"watchdog":watch,"isolation":isolated_motion,
                        "post_watchdog_drift_m":drift,"physical_stop":physical_stop,
                        "received":d[n]["received"],"pass":bool(watch and isolated_motion and physical_stop and d[n]["received"]>0)}
                phases.append(result); print("STEP03_TEST_RESULT",json.dumps(result),flush=True)
                phase+=1; start=None
    except Exception as exc:
        error=repr(exc); print("STEP03_ROS_ERROR",error,flush=True)
    finally:
        for pub in pubs.values(): pub.publish(Twist())
        bag_forced=False
        if bag.poll() is None:
            bag.send_signal(signal.SIGINT)
            try: bag.wait(timeout=20)
            except subprocess.TimeoutExpired:
                bag_forced=True; bag.terminate()
                try: bag.wait(timeout=5)
                except subprocess.TimeoutExpired: bag.kill(); bag.wait(timeout=5)
        bag_log.close()
        counts={}
        try:
            info=yaml.safe_load((a.out/"rosbag"/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
            counts={x["topic_metadata"]["name"]:x["message_count"] for x in info["topics_with_message_count"]}
        except (OSError,ValueError,KeyError,TypeError): pass
        bag_ok=not bag_forced and bag.returncode==0 and all(counts.get(t,0)>0 for t in topics)
        telemetry_ok=(evidence["clock"]>0 and evidence["clock_last"]>0 and evidence["clock_monotonic"] and all(evidence["joint_names_ok"].values()) and
            all(all(evidence[k].values()) for k in ("joint_states","odom","tf","tf_static")))
        passed=(not a.manual and error is None and len(phases)==3 and all(x["pass"] for x in phases) and bag_ok and telemetry_ok)
        joy_result=joy.summary() if joy is not None else None
        if joy is not None:
            passed=bool(joy_result["pass"] and error is None and bag_ok and telemetry_ok)
        unscored=(a.manual or a.joy=="gamepad") and error is None
        result={"status":"PASS" if passed else "NOT_VERIFIED" if unscored else "FAIL",
                "joy":joy_result,
                "scope":"DDS isolation and watchdog smoke; odom is simulated ground truth, TF base frames only",
                "joint_state_source":"Isaac Lab live GPU position and velocity via IPC; effort unavailable",
                "error":error,"manual":a.manual,"packets":packets,"latest_sim_time":latest_sim,
                "received_cmd_vel":received,"telemetry":evidence,"tests":phases,"bag_counts":counts,
                "bag_ok":bag_ok,"bag_exit_code":bag.returncode,"bag_forced":bag_forced,"telemetry_ok":telemetry_ok,"formal_status":"NOT_VERIFIED","purchase":"HOLD"}
        tmp=a.out/"ros_summary.tmp"; tmp.write_text(json.dumps(result,indent=2,allow_nan=False)); tmp.replace(a.out/"ros_summary.json")
        print(json.dumps(result,indent=2),flush=True)
        sock.close(); node.destroy_node(); rclpy.shutdown()
    return 0 if passed or unscored else 1

if __name__=="__main__": raise SystemExit(main())
