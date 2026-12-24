#!/usr/bin/env python3
"""Checks slam_nav.launch.py from the outside, as a person would use it. Start the launch file first, then this. Simulation only.

    python3 nav/drive_test.py             # drives to three goals, then walks at a wall, then stops and resumes

Nav2 and SLAM never see /ground_truth; it is only used here, to say how far off they are. The map starts where the robot started,
so the position in the map can be compared with the true one directly.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

GOALS = ((0.8, 0.9, 0.0), (2.4, -0.5, -1.57), (0.0, 0.0, 3.14))       # x, y (m), heading (rad): out, into the second room, back


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Check(Node):
    def __init__(self):
        super().__init__("drive_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.truth = self.odom = self.map = None
        self.create_subscription(PoseStamped, "ground_truth", lambda m: setattr(self, "truth", m.pose), 10)
        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "odom", m.pose.pose), 10)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.raw = self.create_publisher(Twist, "cmd_vel_raw", 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def errors(self):
        """How far the odometry alone and the SLAM position are from the truth: cm, degrees."""
        t = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        out = []
        for p, q in ((self.odom.position, self.odom.orientation), (t.translation, t.rotation)):
            d = yaw(q) - yaw(self.truth.orientation)
            out += [100 * math.hypot(p.x - self.truth.position.x, p.y - self.truth.position.y),
                    math.degrees((d + math.pi) % (2 * math.pi) - math.pi)]
        return out

    def go(self, x, y, heading, limit=240):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        start, sent = self.now(), self.nav.send_goal_async(g)
        rclpy.spin_until_future_complete(self, sent)
        if not sent.result().accepted:
            return "refused", 0
        done = sent.result().get_result_async()
        while not done.done() and self.now() - start < limit:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not done.done():
            sent.result().cancel_goal_async()
            return "too slow", limit
        return ("arrived" if done.result().status == 4 else f"failed ({done.result().status})"), self.now() - start

    def walk(self, v, seconds, w=0.0):
        end, m = self.now() + seconds, Twist()
        m.linear.x, m.angular.z = v, w
        while self.now() < end:
            self.raw.publish(m)
            self.spin(0.1)

    def call(self, name):
        c = self.create_client(Trigger, name)
        c.wait_for_service()
        rclpy.spin_until_future_complete(self, c.call_async(Trigger.Request()))


def main():
    rclpy.init()
    n = Check()
    if not n.nav.wait_for_server(timeout_sec=60):
        raise SystemExit("Nav2 did not start: is slam_nav.launch.py running?")
    began, bad = time.monotonic(), 0
    while n.map is None or n.odom is None or n.truth is None or not n.buffer.can_transform("map", "base_footprint", rclpy.time.Time()):
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.monotonic() - began > 60:
            raise SystemExit("no map or no transform after 60 s: is slam_nav.launch.py running?")
    n.spin(8)
    print("goal (x, y, deg)       result        time   true distance to goal   odometry off      SLAM off")
    for x, y, h in GOALS:
        what, took = n.go(x, y, h)
        n.spin(1)
        try:
            oc, od, sc, sd = n.errors()
        except TransformException as e:
            raise SystemExit(f"lost the transform: {e}")
        p = n.truth.position
        bad += what != "arrived"
        print(f"{x:4.1f} {y:4.1f} {math.degrees(h):5.0f}        {what:12s} {took:4.0f} s   {100 * math.hypot(p.x - x, p.y - y):8.0f} cm        "
              f"{oc:5.1f} cm {od:+5.1f}   {sc:5.1f} cm {sd:+5.1f}", flush=True)
    cells = n.map.data
    print(f"map: {n.map.info.width * n.map.info.resolution:.1f} x {n.map.info.height * n.map.info.resolution:.1f} m, "
          f"{sum(c >= 0 for c in cells) * n.map.info.resolution ** 2:.1f} m2 known")

    # the robot faces the wall at x = -0.80 now (its face); its shell ends 0.19 m in front of its middle
    n.walk(0.09, 14)
    before = n.truth.position.x
    n.walk(0.09, 6)
    gap = n.truth.position.x - 0.19 + 0.80
    held = abs(n.truth.position.x - before) < 0.02
    bad += not (held and gap > 0.02)
    print(f"walk at the wall: {'stopped' if held else 'NOT stopped'}, {100 * gap:.0f} cm between shell and wall", flush=True)

    n.call("stop")
    n.spin(4)
    x0 = n.truth.position.x
    n.walk(-0.09, 4)
    still = abs(n.truth.position.x - x0) < 0.02
    n.call("resume")
    n.spin(5)
    n.walk(-0.09, 6)
    back = n.truth.position.x - x0
    bad += not still or back < 0.1
    print(f"/stop: {'stays down although commands go on' if still else 'STILL MOVES'}; after /resume it backed away {100 * back:.0f} cm")
    print("DRIVE_TEST_OK" if not bad else f"DRIVE_TEST_FAILED ({bad})")
    raise SystemExit(bool(bad))


if __name__ == "__main__":
    main()
