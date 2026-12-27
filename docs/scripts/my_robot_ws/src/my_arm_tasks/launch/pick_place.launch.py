"""Moves the cube.  ros2 launch my_arm_tasks pick_place.launch.py [rounds:=10]     (moveit.launch.py must be running)"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    arm = get_package_share_directory("my_arm_description")
    # The program needs the same description of the arm as move_group does.
    moveit = (MoveItConfigsBuilder("my_arm", package_name="my_arm_moveit_config")
              .robot_description(file_path=os.path.join(arm, "urdf", "my_arm.urdf.xacro"))
              .robot_description_semantic(file_path="config/my_arm.srdf")
              .robot_description_kinematics(file_path="config/kinematics.yaml")
              .joint_limits(file_path="config/joint_limits.yaml")
              .planning_pipelines(pipelines=["ompl"])
              .to_moveit_configs())
    return LaunchDescription([
        DeclareLaunchArgument("rounds", default_value="1"),
        Node(package="my_arm_tasks", executable="pick_place", output="screen",
             parameters=[moveit.robot_description, moveit.robot_description_semantic, moveit.robot_description_kinematics,
                         moveit.joint_limits, {"rounds": ParameterValue(LaunchConfiguration("rounds"), value_type=int)}]),
    ])
