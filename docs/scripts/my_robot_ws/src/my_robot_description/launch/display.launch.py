"""Look at the body in RViz and turn its joints by hand. No simulator."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("my_robot_description")
    model, gui = LaunchConfiguration("model"), LaunchConfiguration("gui")
    urdf = ParameterValue(Command(["xacro ", model]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=PathJoinSubstitution([share, "urdf", "my_robot.urdf.xacro"])),
        DeclareLaunchArgument("gui", default_value="true", description="sliders and RViz"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher", condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(gui),
             arguments=["-d", PathJoinSubstitution([share, "rviz", "display.rviz"])]),
    ])
