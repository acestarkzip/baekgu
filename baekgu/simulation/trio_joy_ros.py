"""STEP04 ROS Joy -> existing namespaced Twist, plus synthetic DDS integration smoke."""
import json
import math
import time
from trio_joy_router import JoyRouter, JOY_TOPIC, STATE_TOPIC, DEADMAN, TIMEOUT, ZERO, frame
from trio_ros_ipc import ROBOTS

class JoyControl:
    def __init__(self,node,pubs,qos,synthetic):
        from sensor_msgs.msg import Joy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        self.node=node; self.pubs=pubs; self.Joy=Joy; self.Twist=Twist; self.String=String
        self.router=JoyRouter()
        self.status=node.create_publisher(String,STATE_TOPIC,10)
        self.sub=node.create_subscription(Joy,JOY_TOPIC,self.callback,qos_profile_sensor_data)
        self.source=node.create_publisher(Joy,JOY_TOPIC,qos) if synthetic else None
        self.synthetic=synthetic
        self.last_tx=0.
        self.phase=0; self.start=None; self.initial=None; self.settled=None
        self.tests=[]; self.timeout_before=0; self.release_before=0
        self.last_reason=None

    def publish_state(self):
        msg=self.String()
        msg.data=json.dumps({"source":"synthetic" if self.synthetic else "gamepad",**self.router.state()},allow_nan=False)
        self.status.publish(msg)

    def callback(self,msg):
        now=time.monotonic()
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        age=(self.node.get_clock().now().nanoseconds-stamp)/1e9
        valid=(stamp>0 and -.05<=age<TIMEOUT and self.node.count_publishers(JOY_TOPIC)==1)
        commands=self.router.accept(list(msg.axes),list(msg.buttons),now,valid_source=valid)
        for n,values in commands.items():
            twist=self.Twist()
            twist.linear.x,twist.linear.y,twist.angular.z=values
            self.pubs[n].publish(twist)
        self.publish_state()

    def poll(self):
        # On input silence do not keep retransmitting the last nonzero Twist.
        # STEP03's independent 0.5-second receiver watchdog then takes over.
        before=self.router.reason
        self.router.expire(time.monotonic())
        if self.router.reason!=before: self.publish_state()

    def inject(self,buttons=(),x=0.):
        msg=self.Joy()
        msg.header.stamp=self.node.get_clock().now().to_msg()
        msg.axes,msg.buttons=frame(*buttons,x=x)
        self.source.publish(msg)

    def advance_test(self,last,ready):
        if not self.synthetic or last is None or self.phase>=4: return
        sim=last["sim_time"]; now=time.monotonic()
        if self.start is None:
            if sim<3. or not ready or self.node.count_publishers(JOY_TOPIC)!=1: return
            self.start=sim; self.settled=None
            self.initial={n:last["robots"][n]["position"][:2] for n in ROBOTS}
            self.timeout_before=self.router.timeouts; self.release_before=self.router.releases
            print("STEP04_JOY_TEST_START",self.phase,flush=True)
        elapsed=sim-self.start
        selected=(ROBOTS[self.phase],) if self.phase<3 else ROBOTS
        silent=self.phase==2
        if now-self.last_tx>=.05 and elapsed<8.:
            self.last_tx=now
            # Neutral, select, release, speed increase twice, arm at center,
            # move for four sim seconds, then release or simulate input loss.
            if elapsed<.25: self.inject()
            elif elapsed<.5: self.inject((self.phase,))
            elif elapsed<.75: self.inject()
            elif elapsed<1.: self.inject((11,))
            elif elapsed<1.25: self.inject()
            elif elapsed<1.5: self.inject((11,))
            elif elapsed<1.75: self.inject()
            elif elapsed<2.: self.inject((DEADMAN,))
            elif elapsed<6.: self.inject((DEADMAN,),1.)
            elif not silent: self.inject()
        if 7.3<=elapsed<8. and self.settled is None:
            self.settled={n:last["robots"][n]["position"][:2] for n in selected}
        if elapsed>=8.:
            data=last["robots"]
            displacement={n:math.dist(self.initial[n],data[n]["position"][:2]) for n in ROBOTS}
            drift=None if self.settled is None else {n:math.dist(self.settled[n],data[n]["position"][:2]) for n in selected}
            stopped=drift is not None and all(v<=.025 for v in drift.values()) and all(max(map(abs,data[n]["motion"]))<.02 for n in selected)
            isolation=all(displacement[n]>=.07 if n in selected else displacement[n]<=.04 for n in ROBOTS)
            watchdog=all(data[n]["reason"]=="watchdog" and data[n]["expired"]>=1 for n in selected)
            release=self.router.releases>self.release_before
            timeout=self.router.timeouts>self.timeout_before
            stop_ok=(timeout and watchdog) if silent else release and all(not any(data[n]["request"]) for n in selected)
            selection_ok=tuple(self.router.selected)==tuple(selected)
            result={"phase":self.phase,"selected":list(selected),"displacement_m":displacement,"drift_m":drift,
                    "selection_ok":selection_ok,"isolation":isolation,"stopped":stopped,
                    "input_timeout":timeout,"receiver_watchdog":watchdog,"deadman_release":release,
                    "stop_ok":stop_ok,"speed":self.router.speed,
                    "pass":bool(selection_ok and isolation and stopped and stop_ok and self.router.speed==1.)}
            self.tests.append(result)
            print("STEP04_JOY_TEST_RESULT",json.dumps(result),flush=True)
            self.phase+=1; self.start=None

    def summary(self):
        return {"mode":"synthetic" if self.synthetic else "gamepad",
                "hardware_verified":False,"state":self.router.state(),"tests":self.tests,
                "pass":bool(self.synthetic and len(self.tests)==4 and all(t["pass"] for t in self.tests)
                            and self.router.speed_changes>=2)}
