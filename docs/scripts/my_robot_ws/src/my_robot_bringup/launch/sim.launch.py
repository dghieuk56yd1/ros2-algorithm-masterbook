"""my_robot in the apartment.  ros2 launch my_robot_bringup sim.launch.py [drive:=control] [gui:=false] [rviz:=false]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare("my_robot_bringup")
    drive, gui, world = (LaunchConfiguration(n) for n in ("drive", "gui", "world"))
    controllers = PathJoinSubstitution([here, "config", "controllers.yaml"])
    xacro_file = PathJoinSubstitution([FindPackageShare("my_robot_description"), "urdf", "my_robot.urdf.xacro"])
    urdf = Command(["xacro ", xacro_file, " drive:=", drive, " controllers:=", controllers])

    def bridge(name, **more):
        file = PathJoinSubstitution([here, "config", name + ".yaml"])
        return Node(package="ros_gz_bridge", executable="parameter_bridge", name=name,
                    parameters=[{"config_file": file}], **more)

    # --8<-- [start:steps]
    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
        launch_arguments={"gz_args": ["-r ", PythonExpression(["'' if '", gui, "' == 'true' else '-s '"]), world]}.items())
    state = Node(package="robot_state_publisher", executable="robot_state_publisher",
                 parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "my_robot", "-x", "-2.5", "-y", "-1.5", "-z", "0.01"])
    # --8<-- [end:steps]

    # --8<-- [start:spawners]
    joints = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"])
    wheels = Node(package="controller_manager", executable="spawner", arguments=["diff_drive_controller"])
    control = LaunchConfigurationEquals("drive", "control")
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joints]), condition=control)
    after_joints = RegisterEventHandler(OnProcessExit(target_action=joints, on_exit=[wheels]), condition=control)
    # --8<-- [end:spawners]

    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="plugin", choices=["plugin", "control"]),
        DeclareLaunchArgument("gui", default_value="true", description="the window of Gazebo"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world", default_value=PathJoinSubstitution([here, "worlds", "apartment.sdf"])),
        SetParameter("use_sim_time", True),
        gazebo, state, spawn, bridge("bridge"),
        bridge("bridge_plugin", condition=LaunchConfigurationEquals("drive", "plugin")),
        after_spawn, after_joints,
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([here, "rviz", "nav.rviz"])]),
    ])
