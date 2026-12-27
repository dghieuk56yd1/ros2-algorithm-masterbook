"""turtlesim and the hunter.  ros2 launch my_robot hunt.launch.py [every:=1.0]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("every", default_value="1.5", description="seconds between two new turtles"),
        Node(package="turtlesim", executable="turtlesim_node"),
        Node(package="my_robot", executable="turtle_hunter", output="screen",
             parameters=[{"every": ParameterValue(LaunchConfiguration("every"), value_type=float)}]),
    ])
