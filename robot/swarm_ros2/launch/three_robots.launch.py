"""Launch three C++ controllers and one kinematic-only simulator."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    names = ['baekgu', 'hwanggu', 'heukgu']
    y_goals = [-0.9, 0.0, 0.9]
    simulator = Node(package='baekgu_swarm_ros2', executable='simple_swarm_sim',
                     name='simple_swarm_sim', output='screen')
    controllers = [
        Node(package='baekgu_swarm_ros2', executable='swarm_controller',
             name=f'{name}_controller', output='screen',
             parameters=[{'robot_name': name,
                          'neighbors': [other for other in names if other != name],
                          'goal_x': 1.0, 'goal_y': y_goals[i]}])
        for i, name in enumerate(names)
    ]
    # Namespace isolates the mock simulator from real robot topics. The guard
    # reads cmd_vel_in and is the sole publisher of final cmd_vel.
    guards = [
        Node(package='baekgu_safety', executable='command_guard_node',
             namespace=f'/baekgu_swarm_sim/{name}', name='command_guard',
             output='screen')
        for name in names
    ]
    return LaunchDescription([simulator, *controllers, *guards])
