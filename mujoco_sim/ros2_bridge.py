#!/usr/bin/env python3
"""MuJoCo BAEKGU on ROS 2 (Jazzy): what SLAM and Nav2 need, from a simulated lidar, IMU and leg odometry. Simulation only.

    python3 ros2_bridge.py                        # crawl gait, 0.1 m/s, no policy file needed
    python3 ros2_bridge.py --gait <export folder> # policy #6 (private), 0.3 m/s
    python3 ros2_bridge.py --view                 # with the MuJoCo window (macOS: mjpython)
    ros2 launch nav/slam_nav.launch.py            # this + slam_toolbox + Nav2
    python3 ros2_bridge.py --open --ros-args -r __ns:=/hwanggu     # a second robot: all names and frames get "hwanggu/"

listens   /cmd_vel (Twist); nothing for 0.5 s = stand still
sends     /scan 10 Hz, /odom and /imu/data and /joint_states 50 Hz, /clock, tf odom -> base_footprint -> base_link -> laser
          /ground_truth (PoseStamped, frame odom): for judging only, never feed it to SLAM or Nav2
services  /stop (std_srvs/Trigger): sit down and stay; /resume: stand up again

The commands pass supervisor.py, the same safety code as on the robot. All other nodes need use_sim_time:=true.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

import nav_sim as ns
from crawl_gait import JOINTS

SILENT = 0.5                                      # s without /cmd_vel after which the robot stands


def quaternion(msg, roll, pitch, yaw):
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a / 2), math.sin(a / 2)) for a in (roll, pitch, yaw))
    msg.w, msg.x = cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy
    msg.y, msg.z = cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy


class Bridge(Node):
    def __init__(self, sim):
        super().__init__("baekgu_mujoco")
        self.sim, self.cmd, self.cmd_t, self.said = sim, (0.0, 0.0, 0.0), -1e9, None
        self.clock = self.create_publisher(Clock, "clock", 10)
        self.scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.odom = self.create_publisher(Odometry, "odom", 10)
        self.imu = self.create_publisher(Imu, "imu/data", qos_profile_sensor_data)
        self.joints = self.create_publisher(JointState, "joint_states", 10)
        self.truth = self.create_publisher(PoseStamped, "ground_truth", 10)
        self.prefix = self.get_namespace().strip("/")      # /tf is shared by all robots, so frames carry the name
        self.tf, self.fixed = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_service(Trigger, "stop", self.on_stop)
        self.create_service(Trigger, "resume", self.on_resume)
        t = self.transform("base_link", "laser", *ns.LIDAR)
        self.fixed.sendTransform(t)

    def on_cmd(self, m):
        cmd = (m.linear.x, m.linear.y, m.angular.z)
        if all(map(math.isfinite, cmd)):
            self.cmd, self.cmd_t = cmd, self.sim.t

    def on_stop(self, _, answer):
        self.sim.stop = True
        answer.success, answer.message = True, "sitting down"
        return answer

    def on_resume(self, _, answer):
        self.sim.resume()
        self.cmd = (0.0, 0.0, 0.0)
        answer.success, answer.message = True, "standing up"
        return answer

    def frame(self, name):
        return f"{self.prefix}/{name}" if self.prefix else name

    def now(self, t=None):
        t = self.sim.t if t is None else max(t, 0.0)
        return rclpy.time.Time(nanoseconds=round(t * 1e9)).to_msg()

    def transform(self, parent, child, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.now(), self.frame(parent), self.frame(child)
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
        quaternion(t.transform.rotation, roll, pitch, yaw)
        return t

    def step(self):
        s = self.sim
        scan = s.step(self.cmd if s.t - self.cmd_t <= SILENT else (0.0, 0.0, 0.0))
        if (s.state, s.falls) != self.said:
            self.said = s.state, s.falls
            self.get_logger().info(f"{s.t:.1f} s: {s.state} {s.why or ''} (falls {s.falls})")
        stamp, o = self.now(), s.odom
        self.clock.publish(Clock(clock=stamp))
        self.tf.sendTransform([self.transform("odom", "base_footprint", o.x, o.y, 0, yaw=o.yaw),
                               self.transform("base_footprint", "base_link", 0, 0, o.height, s.roll, s.pitch)])
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, self.frame("odom"), self.frame("base_footprint")
        m.pose.pose.position.x, m.pose.pose.position.y = float(o.x), float(o.y)
        quaternion(m.pose.pose.orientation, 0, 0, o.yaw)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = map(float, o.v)
        for k, var in ((0, 0.01), (7, 0.01), (35, 0.01)):
            m.pose.covariance[k] = m.twist.covariance[k] = var
        self.odom.publish(m)

        i = Imu()
        i.header.stamp, i.header.frame_id = stamp, self.frame("base_link")
        quaternion(i.orientation, s.roll, s.pitch, o.yaw)
        i.angular_velocity.x, i.angular_velocity.y, i.angular_velocity.z = map(float, s.gyro)
        i.linear_acceleration.x, i.linear_acceleration.y, i.linear_acceleration.z = map(float, s.acc)
        self.imu.publish(i)
        j = JointState(name=list(JOINTS), position=s.q.tolist())
        j.header.stamp = stamp
        self.joints.publish(j)
        p = PoseStamped()
        x, y, yaw = s.truth
        p.header.stamp, p.header.frame_id = stamp, self.frame("odom")
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        quaternion(p.pose.orientation, 0, 0, yaw)
        self.truth.publish(p)

        if scan is not None:
            turn = 1 / ns.TURNS
            n = LaserScan(angle_min=-math.pi, angle_max=math.pi - 2 * math.pi / ns.BEAMS, angle_increment=2 * math.pi / ns.BEAMS,
                          scan_time=turn, time_increment=turn / ns.BEAMS, range_min=ns.RANGE[0], range_max=ns.RANGE[1])
            n.header.stamp, n.header.frame_id = self.now(s.t - turn), self.frame("laser")         # the time of the first beam
            n.ranges = scan.tolist()
            self.scan.publish(n)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--gait", default="crawl", help="crawl, or the folder of an exported policy")
    p.add_argument("--servo", default="servo", choices=("servo", "isaac"), help="see policy_walk.py")
    p.add_argument("--seed", type=int, default=0, help="another robot: calibration errors, servo strength, sensor noise")
    p.add_argument("--speed", type=float, default=1.0, help="1 = real time, 0 = as fast as it goes")
    p.add_argument("--view", nargs="?", const="true", default="false", help="open the MuJoCo window")
    p.add_argument("--open", action="store_true", help="open floor without walls")
    a, _ = p.parse_known_args()
    rclpy.init()
    sim = ns.NavSim(a.gait, a.servo, a.seed, **({"boxes": ()} if a.open else {}))
    node, view = Bridge(sim), None
    if a.view == "true":
        import mujoco.viewer
        view = mujoco.viewer.launch_passive(sim.robot.m, sim.robot.d, show_left_ui=False, show_right_ui=False)
    due = time.monotonic()
    try:
        while rclpy.ok() and (view is None or view.is_running()):
            for _ in range(5):                    # a few waiting messages per step, never blocking
                rclpy.spin_once(node, timeout_sec=0)
            if view:
                with view.lock():
                    node.step()
                view.sync()
            else:
                node.step()
            if a.speed > 0:
                due = max(due + ns.DT / a.speed, time.monotonic() - 0.1)
                time.sleep(max(0.0, due - time.monotonic()))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if view:
            view.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
