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
    return LaunchDescription([simulator, *controllers])
