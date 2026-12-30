"""Three robots cross through the real ROS nodes: no centre distance below 0.6 m and everybody arrives."""
import math
import os
import time
import unittest

import launch
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy

GOAL = {'baekgu': (1.4, -0.15), 'hwanggu': (0.0, 1.4), 'heukgu': (-1.4, 0.15)}


def generate_test_description():
    source = PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('baekgu_swarm_ros2'), 'launch', 'crossing.launch.py'))
    return launch.LaunchDescription([
        IncludeLaunchDescription(source, launch_arguments={
            'avoidance': os.environ.get('BAEKGU_AVOIDANCE', 'brake_aware')}.items()),
        launch_testing.actions.ReadyToTest()])


class TestCrossing(unittest.TestCase):
    def test_cross(self):
        rclpy.init()
        node = rclpy.create_node('crossing_test')
        # Positions of one simulator step share a stamp: compare only those.
        steps, last, nearest, moved_at = {}, {}, [math.inf], []

        def heard(name, msg):
            p = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            if name in last and not moved_at and math.dist(p, last[name]) > 1e-6:
                moved_at.append(time.monotonic())
            last[name] = p
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            now = steps.setdefault(stamp, {})
            now[name] = p
            if len(now) == 3:
                q = list(steps.pop(stamp).values())
                nearest[0] = min(nearest[0], *(math.dist(q[i], q[j]) for i in range(3) for j in range(i)))

        subs = [node.create_subscription(Odometry, f'/baekgu_swarm_sim/{n}/odom',
                                         lambda m, n=n: heard(n, m), 50) for n in GOAL]
        try:
            end = time.monotonic() + 60
            arrived = False
            while not arrived and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                arrived = len(last) == 3 and all(math.dist(last[n], GOAL[n]) <= 0.12 for n in GOAL)
            took = time.monotonic() - moved_at[0] if moved_at else math.inf
            print(f'CROSSING arrived={arrived} time={took:.2f}s nearest={nearest[0]:.4f}m', flush=True)
            self.assertTrue(arrived, last)
            self.assertLess(took, 30.0)
            self.assertGreaterEqual(nearest[0], 0.6)
        finally:
            del subs
            node.destroy_node()
            rclpy.shutdown()
