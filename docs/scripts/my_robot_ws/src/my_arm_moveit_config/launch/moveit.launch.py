"""The arm, its controllers and move_group.  ros2 launch my_arm_moveit_config moveit.launch.py [rviz:=true]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    arm, here = get_package_share_directory("my_arm_description"), get_package_share_directory("my_arm_moveit_config")
    # --8<-- [start:builder]
    moveit = (MoveItConfigsBuilder("my_arm", package_name="my_arm_moveit_config")
              .robot_description(file_path=os.path.join(arm, "urdf", "my_arm.urdf.xacro"))
              .robot_description_semantic(file_path="config/my_arm.srdf")
              .robot_description_kinematics(file_path="config/kinematics.yaml")
              .joint_limits(file_path="config/joint_limits.yaml")
              .trajectory_execution(file_path="config/moveit_controllers.yaml")
              .planning_pipelines(pipelines=["ompl"])
              .to_moveit_configs())
    # --8<-- [end:builder]
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(arm, "launch", "arm.launch.py"))),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[moveit.to_dict()]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(here, "rviz", "moveit.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic, moveit.planning_pipelines,
                         moveit.robot_description_kinematics, moveit.joint_limits]),
    ])
