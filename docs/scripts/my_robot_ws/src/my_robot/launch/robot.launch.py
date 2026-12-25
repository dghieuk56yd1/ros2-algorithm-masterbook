"""The gate and the action server. Usage: ros2 launch my_robot robot.launch.py [name:=amr1] [params:=file.yaml]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default = PathJoinSubstitution([FindPackageShare("my_robot"), "config", "robot.yaml"])
    common = {"package": "my_robot", "namespace": LaunchConfiguration("name"), "output": "screen"}
    return LaunchDescription([
        DeclareLaunchArgument("name", default_value="", description="namespace of the robot"),
        DeclareLaunchArgument("params", default_value=default, description="parameter file"),
        Node(executable="safety_gate", parameters=[LaunchConfiguration("params")],
             respawn=True, respawn_delay=1.0, **common),
        Node(executable="drive_distance", **common),
    ])
