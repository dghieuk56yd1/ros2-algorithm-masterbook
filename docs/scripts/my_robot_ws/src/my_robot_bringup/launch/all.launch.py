"""One command for the whole simulation.  ros2 launch my_robot_bringup all.launch.py [mode:=nav|slam|explore] [gui:=false] [rviz:=true]

nav      drive on the saved map
slam     draw a map while you drive with the keyboard
explore  the robot draws the map alone
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def mode_in(*names):
        """'true' when mode is one of the names. Decided when the file runs, not when it is read."""
        return PythonExpression(["'true' if '", LaunchConfiguration("mode"), f"' in {names!r} else 'false'"])

    def include(name, when, **arguments):
        file = PathJoinSubstitution([FindPackageShare("my_robot_bringup"), "launch", name + ".launch.py"])
        return IncludeLaunchDescription(file, launch_arguments=arguments.items(), condition=IfCondition(when))

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="nav", choices=["nav", "slam", "explore"]),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        include("sim", "true", gui=LaunchConfiguration("gui"), rviz=LaunchConfiguration("rviz")),
        include("slam", mode_in("slam", "explore")),
        include("nav", mode_in("nav", "explore"), slam=mode_in("explore"), rviz="false"),
        Node(package="my_robot_apps", executable="explore", output="screen", condition=IfCondition(mode_in("explore")),
             parameters=[{"use_sim_time": True}]),
    ])
