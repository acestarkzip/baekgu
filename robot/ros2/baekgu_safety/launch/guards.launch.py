"""One command guard per robot: ros2 launch baekgu_safety guards.launch.py robots:=baekgu,hwanggu sim:=true"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def guards(context):
    sim = LaunchConfiguration("sim").perform(context) == "true"
    vx, wz = (float(LaunchConfiguration(k).perform(context)) for k in ("vx", "wz"))
    limits = {"low": [-vx, 0.0, -wz], "high": [vx, 0.0, wz]}
    return [Node(package="baekgu_safety", executable="command_guard_node", namespace=name, output="screen",
                 parameters=[limits, {"use_sim_time": sim}],
                 remappings=[("/clock", f"/{name}/clock")] if sim else [])          # each simulator has its own clock
            for name in LaunchConfiguration("robots").perform(context).split(",")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robots", default_value="baekgu"), DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("vx", default_value="0.1", description="m/s, crawl gait"),
        DeclareLaunchArgument("wz", default_value="0.3", description="rad/s, crawl gait"), OpaqueFunction(function=guards)])
