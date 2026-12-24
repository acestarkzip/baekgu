"""MuJoCo BAEKGU + slam_toolbox + Nav2. Simulation only.

    ros2 launch nav/slam_nav.launch.py                       # crawl gait
    ros2 launch nav/slam_nav.launch.py gait:=/path/to/export # a policy; raise the speeds in nav2.yaml yourself
    ros2 launch nav/slam_nav.launch.py python:=/path/venv/bin/python3 view:=true rviz:=true

path of a command: Nav2 controller or a person -> /cmd_vel_raw -> collision_monitor (slows and stops at obstacles) -> /cmd_vel -> robot
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration as Arg
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = Path(__file__).resolve().parent
SIM = {"use_sim_time": True}
NAV = ("controller_server", "planner_server", "behavior_server", "bt_navigator", "collision_monitor")
PACKAGE = dict(controller_server="nav2_controller", planner_server="nav2_planner", behavior_server="nav2_behaviors",
               bt_navigator="nav2_bt_navigator", collision_monitor="nav2_collision_monitor")


def generate_launch_description():
    config = str(HERE / "nav2.yaml")
    robot = ExecuteProcess(output="screen", cmd=[
        Arg("python"), str(HERE.parent / "ros2_bridge.py"), "--gait", Arg("gait"), "--seed", Arg("seed"), "--speed", Arg("speed"),
        "--view", Arg("view")])
    nodes = [Node(package=PACKAGE[n], executable=n, name=n, output="screen", parameters=[config, SIM],
                  remappings=[] if n == "collision_monitor" else [("cmd_vel", "cmd_vel_raw")]) for n in NAV]
    return LaunchDescription([
        DeclareLaunchArgument("gait", default_value="crawl"),
        DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("python", default_value="python3", description="a Python with mujoco and rclpy (macOS window: mjpython)"),
        DeclareLaunchArgument("view", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        robot,
        RegisterEventHandler(OnProcessExit(target_action=robot, on_exit=[EmitEvent(event=Shutdown(reason="simulation ended"))])),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen", parameters=[config, SIM]),
        *nodes,
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation", output="screen",
             parameters=[SIM, {"autostart": True, "node_names": ["slam_toolbox", *NAV], "bond_timeout": 0.0}]),
        Node(package="rviz2", executable="rviz2", parameters=[SIM], condition=IfCondition(Arg("rviz")),
             arguments=["-d", PathJoinSubstitution([FindPackageShare("nav2_bringup"), "rviz", "nav2_default_view.rviz"])]),
    ])
