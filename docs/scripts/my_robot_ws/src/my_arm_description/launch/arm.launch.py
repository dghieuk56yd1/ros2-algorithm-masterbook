"""The arm with its controllers and no MoveIt.  ros2 launch my_arm_description arm.launch.py [rviz:=true]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("my_arm_description")
    urdf = ParameterValue(Command(["xacro ", PathJoinSubstitution([share, "urdf", "my_arm.urdf.xacro"]),
                                   " hardware:=", LaunchConfiguration("hardware")]), value_type=str)
    controllers = PathJoinSubstitution([share, "config", "arm_controllers.yaml"])
    joints = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"])
    movers = Node(package="controller_manager", executable="spawner", arguments=["arm_controller", "gripper_controller"])
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="mock_components/GenericSystem", description="the ros2_control plugin"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[{"robot_description": urdf}, controllers]),
        joints,
        RegisterEventHandler(OnProcessExit(target_action=joints, on_exit=[movers])),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")), arguments=["-f", "world"]),
    ])
