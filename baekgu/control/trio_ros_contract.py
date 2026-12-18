"""ROS 2 command ingress contract and simulation-only dry-run node.
No actuator, firmware, serial, or live simulator connection.
Run without ROS to execute routing self-test; use --ros-probe only on isolated DDS.
"""
import math
import sys
import time

ROBOTS=("baekgu","hwanggu","heukgu")
TOPICS={n:f"/{n}/cmd_vel" for n in ROBOTS}
TIMEOUT=.5
MAX_LINEAR=.15
MAX_ANGULAR=.5

def classify(linear, angular):
    if not all(math.isfinite(x) for x in (linear,angular)):
        return "stop"
    if abs(linear)>MAX_LINEAR or abs(angular)>MAX_ANGULAR:
        return "stop"
    if abs(linear)>1e-6 and abs(angular)>1e-6:
        return "stop"
    return ("forward" if linear>0 else "backward") if abs(linear)>1e-6 else (
        ("left" if angular>0 else "right") if abs(angular)>1e-6 else "stop")

class Router:
    def __init__(self):
        self.state={}
    def accept(self,robot,linear,angular,now,unsupported=False):
        if robot not in ROBOTS or not math.isfinite(now):
            raise ValueError("Unknown robot or clock")
        command="stop" if unsupported else classify(linear,angular)
        self.state[robot]=(command,now)
    def snapshot(self,now):
        return {n:self.state[n][0] if n in self.state and
                0<=now-self.state[n][1]<TIMEOUT else "stop" for n in ROBOTS}

def self_test():
    router=Router()
    assert router.snapshot(0)==dict.fromkeys(ROBOTS,"stop")
    router.accept("baekgu",.1,0,1.)
    router.accept("hwanggu",0,-.2,1.2)
    assert router.snapshot(1.3)==dict(baekgu="forward",hwanggu="right",heukgu="stop")
    assert router.snapshot(1.5)==dict(baekgu="stop",hwanggu="right",heukgu="stop")
    router.accept("heukgu",.1,.1,2.)
    assert router.snapshot(2.)["heukgu"]=="stop"
    for x,y in ((float("nan"),0),(.16,0),(0,.6),(float("inf"),0)):
        assert classify(x,y)=="stop"
    router.accept("baekgu",.1,0,3.,unsupported=True)
    assert router.snapshot(3.)["baekgu"]=="stop"
    assert router.snapshot(2.9)==dict.fromkeys(ROBOTS,"stop")
    assert classify(-.1,0)=="backward" and classify(0,.3)=="left"
    try: router.accept("unknown",.1,0,4.)
    except ValueError: pass
    else: raise AssertionError("unknown robot accepted")
    print("TRIO_ROUTER_SELF_TEST PASS; ROS DDS and physics NOT_RUN")

def ros_probe():
    import os
    # Explicitly require local-only isolated domain; no install or automatic DDS changes.
    if os.environ.get("ROS_DOMAIN_ID")!="76" or os.environ.get("ROS_LOCALHOST_ONLY")!="1":
        raise SystemExit("Set ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 for isolated probe")
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    rclpy.init()
    node=Node("baekgu_trio_dry_run")
    router=Router()
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    publishers={n:node.create_publisher(String,f"/trio_preview/{n}/requested_motion",qos) for n in ROBOTS}
    def callback(n,msg):
        extra=(msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y)
        router.accept(n,msg.linear.x,msg.angular.z,time.monotonic(),
                      unsupported=any(not math.isfinite(x) or abs(x)>1e-6 for x in extra))
    subscriptions=[node.create_subscription(Twist,TOPICS[n],lambda msg,n=n:callback(n,msg),qos) for n in ROBOTS]
    def publish():
        for n,command in router.snapshot(time.monotonic()).items():
            msg=String(); msg.data=command; publishers[n].publish(msg)
    timer=node.create_timer(.1,publish)
    node.get_logger().info("DRY RUN ONLY: requested_motion is not actuation; timeout 0.5s")
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=="__main__":
    if sys.argv[1:]==["--ros-probe"]: ros_probe()
    elif not sys.argv[1:]: self_test()
    else: raise SystemExit("Usage: trio_ros_contract.py [--ros-probe]")
