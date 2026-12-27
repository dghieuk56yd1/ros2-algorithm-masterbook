"""Zones around the robot, one owner for /cmd_vel, and the health monitor. Start it before nav.launch.py cmd_out:=cmd_vel_smoothed"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("my_robot_bringup"), "config", "safety.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
        Node(package="nav2_collision_monitor", executable="collision_monitor", output="screen", parameters=[params]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_safety",
             output="screen", parameters=[{"autostart": True, "node_names": ["collision_monitor"]}]),
        Node(package="twist_mux", executable="twist_mux", output="screen", parameters=[params],
             remappings=[("cmd_vel_out", "cmd_vel")]),
        Node(package="my_robot_apps", executable="health_monitor", output="screen"),
    ])
