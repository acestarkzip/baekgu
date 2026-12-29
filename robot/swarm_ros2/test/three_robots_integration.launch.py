"""ROS integration smoke: only kinematic simulation topics, never hardware."""
import math
import os
import time
import unittest

import launch
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from std_msgs.msg import String


def generate_test_description():
    source = PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('baekgu_swarm_ros2'), 'launch', 'three_robots.launch.py'))
    probe = Node(package='baekgu_swarm_ros2', executable='swarm_controller',
                 name='probe_controller', parameters=[{'robot_name': 'probe',
                 'neighbors': ['peer'], 'goal_x': 1.0, 'goal_y': 0.0}])
    return launch.LaunchDescription([
        IncludeLaunchDescription(source), probe, launch_testing.actions.ReadyToTest(),
    ])


class TestThreeRobots(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_three_move_and_stale_neighbor_stops_probe(self):
        node = rclpy.create_node('swarm_integration_test')
        self.addCleanup(node.destroy_node)
        names = ('baekgu', 'hwanggu', 'heukgu')
        positions = {n: [] for n in names}
        statuses = {n: [] for n in names}
        handles = []
        for name in names:
            handles.append(node.create_subscription(
                Odometry, f'/baekgu_swarm_sim/{name}/odom',
                lambda msg, n=name: positions[n].append(msg.pose.pose.position.x), 10))
            handles.append(node.create_subscription(
                String, f'/baekgu_swarm_sim/{name}/swarm_status',
                lambda msg, n=name: statuses[n].append(msg.data), 10))
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(len(positions[n]) > 1 and positions[n][-1] - positions[n][0] > 0.03
                   and 'running' in statuses[n] for n in names):
                break
        for name in names:
            self.assertGreater(len(positions[name]), 1, name)
            self.assertGreater(positions[name][-1] - positions[name][0], 0.03, name)
            self.assertIn('running', statuses[name], name)

        self_pub = node.create_publisher(Odometry, '/baekgu_swarm_sim/probe/odom', 10)
        peer_pub = node.create_publisher(Odometry, '/baekgu_swarm_sim/peer/odom', 10)
        probe_status, probe_cmd = [], []
        handles.append(node.create_subscription(String, '/baekgu_swarm_sim/probe/swarm_status',
                                                 lambda msg: probe_status.append(msg.data), 10))
        handles.append(node.create_subscription(Twist, '/baekgu_swarm_sim/probe/cmd_vel',
                                                 lambda msg: probe_cmd.append((msg.linear.x, msg.linear.y, msg.angular.z)), 10))

        def send(pub, name, x):
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.child_frame_id = name + '/base_link'
            msg.pose.pose.position.x = x
            msg.pose.pose.orientation.w = 1.0
            pub.publish(msg)

        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            send(self_pub, 'probe', 0.0)
            send(peer_pub, 'peer', 2.0)
            rclpy.spin_once(node, timeout_sec=0.05)
            if 'running' in probe_status and any(abs(cmd[0]) > 0.01 for cmd in probe_cmd):
                break
        self.assertIn('running', probe_status)
        self.assertTrue(any(abs(cmd[0]) > 0.01 for cmd in probe_cmd))
        # Keep own state fresh but stop the neighbour; no stale packet may
        # keep the robot moving. Then inspect the most recent command.
        until = time.monotonic() + 1.0
        while time.monotonic() < until:
            send(self_pub, 'probe', 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
        self.assertIn('stop_missing_stale_or_invalid', probe_status)
        self.assertTrue(probe_cmd)
        self.assertTrue(all(math.isclose(x, 0.0, abs_tol=1e-12) for x in probe_cmd[-1]))

        # Restore a valid neighbour, then send a NaN packet. Invalid input
        # must invalidate the cache rather than refreshing the old pose.
        deadline = time.monotonic() + 3.0
        probe_status.clear()
        while time.monotonic() < deadline:
            send(self_pub, 'probe', 0.0)
            send(peer_pub, 'peer', 2.0)
            rclpy.spin_once(node, timeout_sec=0.05)
            if 'running' in probe_status:
                break
        self.assertIn('running', probe_status)
        probe_status.clear()
        bad = Odometry()
        bad.header.stamp = node.get_clock().now().to_msg()
        bad.header.frame_id = 'map'
        bad.child_frame_id = 'peer/base_link'
        bad.pose.pose.orientation.w = 1.0
        bad.pose.pose.position.x = float('nan')
        peer_pub.publish(bad)
        until = time.monotonic() + 0.25
        while time.monotonic() < until:
            send(self_pub, 'probe', 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        self.assertIn('stop_missing_stale_or_invalid', probe_status)
        self.assertTrue(all(math.isclose(x, 0.0, abs_tol=1e-12) for x in probe_cmd[-1]))
