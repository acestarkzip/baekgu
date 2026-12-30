"""Three robots crossing: controllers, command guards and the kinematic-only simulator. No hardware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

START = {'baekgu': (-1.4, -0.15), 'hwanggu': (0.0, -1.4), 'heukgu': (1.4, 0.15)}
GOAL = {'baekgu': (1.4, -0.15), 'hwanggu': (0.0, 1.4), 'heukgu': (-1.4, 0.15)}


def generate_launch_description():
    names = list(START)
    nodes = [Node(package='baekgu_swarm_ros2', executable='simple_swarm_sim', name='simple_swarm_sim', output='screen',
                  parameters=[{'robots': names, 'initial_x': [START[n][0] for n in names],
                               'initial_y': [START[n][1] for n in names]}])]
    for n in names:
        nodes.append(Node(package='baekgu_swarm_ros2', executable='swarm_controller', name=f'{n}_controller', output='screen',
                          parameters=[{'robot_name': n, 'neighbors': [o for o in names if o != n],
                                       'goal_x': GOAL[n][0], 'goal_y': GOAL[n][1],
                                       'avoidance': LaunchConfiguration('avoidance')}]))
        nodes.append(Node(package='baekgu_safety', executable='command_guard_node', namespace=f'/baekgu_swarm_sim/{n}',
                          name='command_guard', output='screen'))
    return LaunchDescription([DeclareLaunchArgument('avoidance', default_value='brake_aware'), *nodes])
