"""Kinematic-only integration test; all topics use a simulation namespace."""
import math
import os
import time
import unittest

import launch
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


PREFIX = '/baekgu_swarm_sim'
ROBOTS = ('baekgu', 'hwanggu', 'heukgu')


def generate_test_description():
    source = PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('baekgu_swarm_ros2'), 'launch', 'three_robots.launch.py'))
    probe = Node(package='baekgu_swarm_ros2', executable='swarm_controller',
                 name='probe_controller', parameters=[{'robot_name': 'probe',
                 'neighbors': ['peer'], 'goal_x': 1.0, 'goal_y': 0.0}])
    guards = [
        Node(package='baekgu_safety', executable='command_guard_node',
             namespace=f'{PREFIX}/{name}', name='command_guard', output='screen')
        for name in ('probe', 'lossprobe')
    ]
    return launch.LaunchDescription([
        IncludeLaunchDescription(source), probe, *guards, launch_testing.actions.ReadyToTest(),
    ])


class TestGuardedSwarm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_chain_and_failures(self):
        node = rclpy.create_node('guarded_swarm_integration_test')
        self.addCleanup(node.destroy_node)
        positions = {name: [] for name in ROBOTS}
        statuses = {}
        final = {}
        swarm_status = {}
        last_input = {}
        handles = []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in (*ROBOTS, 'probe', 'lossprobe'):
            handles.append(node.create_subscription(
                String, f'{PREFIX}/{name}/guard/state',
                lambda msg, n=name: statuses.update({n: msg.data}), latched))
            handles.append(node.create_subscription(
                Twist, f'{PREFIX}/{name}/cmd_vel',
                lambda msg, n=name: final.update(
                    {n: (msg.linear.x, msg.linear.y, msg.angular.z)}), 10))
        for name in ROBOTS:
            handles.append(node.create_subscription(
                Odometry, f'{PREFIX}/{name}/odom',
                lambda msg, n=name: positions[n].append(msg.pose.pose.position.x), 10))
            handles.append(node.create_subscription(
                TwistStamped, f'{PREFIX}/{name}/cmd_vel_in',
                lambda msg, n=name: last_input.update({n: msg}), qos_profile_sensor_data))
            handles.append(node.create_subscription(
                String, f'{PREFIX}/{name}/swarm_status',
                lambda msg, n=name: swarm_status.update({n: msg.data}), 10))
        handles.append(node.create_subscription(
            String, f'{PREFIX}/probe/swarm_status',
            lambda msg: swarm_status.update({'probe': msg.data}), 10))
        handles.append(node.create_subscription(
            TwistStamped, f'{PREFIX}/probe/cmd_vel_in',
            lambda msg: last_input.update({'probe': msg}), qos_profile_sensor_data))

        self_pub = node.create_publisher(Odometry, f'{PREFIX}/probe/odom', 10)
        peer_pub = node.create_publisher(Odometry, f'{PREFIX}/peer/odom', 10)
        imu_pubs = {name: node.create_publisher(
            Imu, f'{PREFIX}/{name}/imu/data', qos_profile_sensor_data)
            for name in ('probe', 'lossprobe')}
        loss_pub = node.create_publisher(TwistStamped, f'{PREFIX}/lossprobe/cmd_vel_in', 10)
        settings = {'odd_peer': None, 'peer': True, 'bad_peer': False, 'loss_send': True,
                    'loss_age': 0.0, 'loss_nan': False, 'bad_imu': False}

        def send_odom(pub, name, x, shift=0.0):
            msg = Odometry()
            msg.header.stamp = (node.get_clock().now() + Duration(seconds=shift)).to_msg()
            msg.header.frame_id = 'map'
            msg.child_frame_id = name + '/base_link'
            msg.pose.pose.position.x = x
            msg.pose.pose.orientation.w = 1.0
            pub.publish(msg)

        def publish_inputs():
            send_odom(self_pub, 'probe', 0.0)
            if settings['odd_peer'] is not None:
                # Late, far-future or repeated: sent besides the good stream.
                send_odom(peer_pub, 'peer', 2.0, settings['odd_peer'])
            if settings['peer']:
                send_odom(peer_pub, 'peer', float('nan') if settings['bad_peer'] else 2.0)
            stamp = node.get_clock().now()
            for name, pub in imu_pubs.items():
                msg = Imu()
                msg.header.stamp = stamp.to_msg()
                msg.orientation.w = 1.0
                if name == 'lossprobe' and settings['bad_imu']:
                    msg.orientation_covariance[0] = -1.0
                pub.publish(msg)
            if settings['loss_send']:
                cmd = TwistStamped()
                cmd.header.stamp = (
                    stamp - Duration(seconds=settings['loss_age'])).to_msg()
                cmd.twist.linear.x = float('nan') if settings['loss_nan'] else 0.15
                loss_pub.publish(cmd)

        handles.append(node.create_timer(0.02, publish_inputs))

        def until(predicate, timeout, label):
            end = time.monotonic() + timeout
            while not predicate():
                self.assertLess(time.monotonic(), end,
                                f'{label}: guard={statuses} swarm={swarm_status} final={final}')
                rclpy.spin_once(node, timeout_sec=0.03)

        def zero(name):
            return name in final and all(math.isclose(v, 0.0, abs_tol=1e-9) for v in final[name])

        def spin_for(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)

        # 3 independent controllers must move their own models through 3 guards.
        until(lambda: all(len(positions[n]) > 1 and positions[n][-1] - positions[n][0] > 0.03
                          and statuses.get(n) == 'RUN none' and n in last_input
                          for n in ROBOTS), 15, 'three guarded robots move')
        for name in ROBOTS:
            writers = node.get_publishers_info_by_topic(f'{PREFIX}/{name}/cmd_vel')
            self.assertEqual([(w.node_namespace, w.node_name) for w in writers],
                             [(f'{PREFIX}/{name}', 'command_guard')])
            self.assertEqual(last_input[name].header.frame_id, f'{name}/base_link')
            self.assertGreater(last_input[name].header.stamp.sec, 0)

        # Withhold one real simulator odometry publisher while preserving its
        # fake IMU. All three controllers depend on that source and must stop.
        fault_client = node.create_client(SetBool, f'{PREFIX}/baekgu/test/odom_enabled')
        until(fault_client.service_is_ready, 5, 'fault service ready')
        request = SetBool.Request()
        request.data = False
        response = fault_client.call_async(request)
        until(response.done, 3, 'fault injected')
        self.assertTrue(response.result().success)
        loss_started = time.monotonic()
        until(lambda: all(swarm_status.get(n) == 'stop_missing_stale_or_invalid'
                          for n in ROBOTS), 2, 'all robots detect missing state')
        request_elapsed = time.monotonic() - loss_started
        until(lambda: all(statuses.get(n) == 'STOP cut' and zero(n)
                          for n in ROBOTS), 2, 'all guards latched at zero')
        zero_elapsed = time.monotonic() - loss_started
        print(f'ODOM_LOSS three robots: stop request {request_elapsed:.3f}s; '
              f'final command zero {zero_elapsed:.3f}s after fault acknowledgment',
              flush=True)
        self.assertLess(request_elapsed, 1.0)
        self.assertLess(zero_elapsed, 0.8)

        # An early manual reset must not defeat an ongoing stale-data fault.
        early_reset = node.create_client(Trigger, f'{PREFIX}/baekgu/guard/reset')
        until(early_reset.service_is_ready, 3, 'early reset service')
        reply = early_reset.call_async(Trigger.Request())
        until(reply.done, 3, 'early reset')
        self.assertTrue(reply.result().success)
        spin_for(0.4)
        self.assertEqual(statuses.get('baekgu'), 'STOP cut')
        self.assertTrue(zero('baekgu'))
        handles.append(early_reset)

        request = SetBool.Request()
        request.data = True
        response = fault_client.call_async(request)
        until(response.done, 3, 'fault cleared')
        self.assertTrue(response.result().success)
        until(lambda: all(swarm_status.get(n) == 'running' for n in ROBOTS),
              5, 'fresh state restored')
        spin_for(0.2)
        self.assertTrue(all(statuses.get(n) == 'STOP cut' and zero(n) for n in ROBOTS))
        for name in ROBOTS:
            reset = node.create_client(Trigger, f'{PREFIX}/{name}/guard/reset')
            until(reset.service_is_ready, 3, f'{name} reset service')
            reply = reset.call_async(Trigger.Request())
            until(reply.done, 3, f'{name} explicit reset')
            self.assertTrue(reply.result().success)
            handles.append(reset)
        until(lambda: all(statuses.get(n) == 'RUN none' and
                          final.get(n, (0,))[0] > 0.01 for n in ROBOTS),
              5, 'all robots resume after fresh state')

        # Probe uses the real swarm controller and guard; neighbour dropout
        # must lead to a zero *final* command after the guard's rate limit.
        until(lambda: swarm_status.get('probe') == 'running' and
              final.get('probe', (0,))[0] > 0.03, 5, 'probe running')
        settings['peer'] = False
        until(lambda: swarm_status.get('probe') == 'stop_missing_stale_or_invalid'
              and statuses.get('probe') == 'STOP cut' and zero('probe'),
              3, 'missing neighbor latches final zero')

        # Restore fresh input, then inject invalid neighbour position.
        settings['peer'] = True
        until(lambda: swarm_status.get('probe') == 'running', 5, 'probe fresh state')
        spin_for(0.1)
        self.assertEqual(statuses.get('probe'), 'STOP cut')
        reset = node.create_client(Trigger, f'{PREFIX}/probe/guard/reset')
        until(reset.service_is_ready, 3, 'probe reset service')
        reply = reset.call_async(Trigger.Request())
        until(reply.done, 3, 'probe explicit reset')
        self.assertTrue(reply.result().success)
        handles.append(reset)
        until(lambda: statuses.get('probe') == 'RUN none' and
              final.get('probe', (0,))[0] > 0.03, 5, 'probe recovered')
        for shift in (-0.05, 0.2, -0.4, 0.005):
            settings['odd_peer'] = shift
            spin_for(0.4)
            self.assertEqual(statuses.get('probe'), 'RUN none', f'odd neighbour stamps {shift} s')
        settings['peer'] = False  # only far-future stamps left: these must not count as fresh
        settings['odd_peer'] = 0.2
        until(lambda: statuses.get('probe') == 'STOP cut' and zero('probe'), 2, 'only odd neighbour stamps stop')
        settings['peer'], settings['odd_peer'] = True, None
        until(lambda: swarm_status.get('probe') == 'running', 3, 'good neighbour stamps return')
        odd_reset = node.create_client(Trigger, f'{PREFIX}/probe/guard/reset')
        until(odd_reset.service_is_ready, 3, 'probe reset service')
        reply = odd_reset.call_async(Trigger.Request())
        until(reply.done, 3, 'probe reset')
        handles.append(odd_reset)
        until(lambda: statuses.get('probe') == 'RUN none', 3, 'probe runs again')
        settings['bad_peer'] = True
        until(lambda: swarm_status.get('probe') == 'stop_missing_stale_or_invalid'
              and statuses.get('probe') == 'STOP cut' and zero('probe'),
              3, 'invalid neighbor latches final zero')

        # Independent guard receives valid then absent/stale/NaN commands.
        until(lambda: statuses.get('lossprobe') == 'RUN none' and
              final.get('lossprobe', (0,))[0] > 0.03, 5, 'command probe running')
        settings['loss_send'] = False
        loss_started = time.monotonic()
        until(lambda: statuses.get('lossprobe') == 'STAND link_lost'
              and zero('lossprobe'), 3, 'lost command reaches final zero')
        print(f'COMMAND_LOSS probe: final zero {time.monotonic() - loss_started:.3f}s '
              'after test stops publication', flush=True)
        settings['loss_age'] = 0.5
        settings['loss_send'] = True
        spin_for(0.6)
        until(lambda: statuses.get('lossprobe') == 'STAND link_lost'
              and zero('lossprobe'), 2, 'old command rejected')
        settings['loss_age'] = 0.0
        until(lambda: statuses.get('lossprobe') == 'RUN none' and
              final.get('lossprobe', (0,))[0] > 0.03, 5, 'fresh command resumes')
        settings['loss_nan'] = True
        until(lambda: statuses.get('lossprobe') == 'STAND bad_command'
              and zero('lossprobe'), 3, 'NaN command reaches final zero')
        settings['bad_imu'] = True
        until(lambda: statuses.get('lossprobe') == 'STOP bad_tilt'
              and zero('lossprobe'), 3, 'invalid IMU latches stop')
