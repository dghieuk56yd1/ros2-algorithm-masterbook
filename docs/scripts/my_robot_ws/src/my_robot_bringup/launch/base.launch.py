"""The wheels of the real robot.  ros2 launch my_robot_bringup base.launch.py [port:=/dev/esp32_base]

Without a robot:  ros2 run my_robot_hardware fake_board.py    and then    port:=/tmp/wheel_board
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controllers = PathJoinSubstitution([FindPackageShare("my_robot_bringup"), "config", "controllers.yaml"])
    xacro_file = PathJoinSubstitution([FindPackageShare("my_robot_description"), "urdf", "my_robot.urdf.xacro"])
    urdf = ParameterValue(Command(["xacro ", xacro_file, " drive:=serial port:=", LaunchConfiguration("port")]), value_type=str)
    # --8<-- [start:nodes]
    state = Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}])
    manager = Node(package="controller_manager", executable="ros2_control_node", output="screen",
                   parameters=[{"robot_description": urdf}, controllers],
                   remappings=[("/diff_drive_controller/cmd_vel_unstamped", "/cmd_vel"), ("/diff_drive_controller/odom", "/odom")])
    joints = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"])
    wheels = Node(package="controller_manager", executable="spawner", arguments=["diff_drive_controller"])
    # --8<-- [end:nodes]
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/esp32_base"),
        state, manager, joints,
        RegisterEventHandler(OnProcessExit(target_action=joints, on_exit=[wheels])),
    ])
