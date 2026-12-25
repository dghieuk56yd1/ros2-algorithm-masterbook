"""Run repo A or repo C under ros-controls/mujoco_ros2_control on ROS 2 Humble.

ros2 launch ./mujoco_ros2_control.launch.py urdf:=arm.urdf mjcf:=/abs/arm.xml \
     controllers:=.../arm_bringup/config/controllers.yaml spawn:="joint_state_broadcaster arm_controller"
ros2 launch ./mujoco_ros2_control.launch.py urdf:=amr.urdf mjcf:=/abs/amr.xml \
     controllers:=mujoco_diff_drive.yaml spawn:="joint_state_broadcaster diff_drive_controller"
"""
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# --8<-- [start:swap]
def with_mujoco(urdf, mjcf, headless, wheels=("left_wheel_joint", "right_wheel_joint")):
    """Point the <ros2_control> block at the simulator; write one if the URDF has none (repo A)."""
    root = ET.fromstring(urdf)
    system = root.find("ros2_control")
    if system is None:
        system = ET.SubElement(root, "ros2_control", name="MujocoSystem", type="system")
        ET.SubElement(system, "hardware")
        for name in wheels:
            joint = ET.SubElement(system, "joint", name=name)
            ET.SubElement(joint, "command_interface", name="velocity")
            for state in ("position", "velocity", "effort"):
                ET.SubElement(joint, "state_interface", name=state)
    hardware = system.find("hardware")
    hardware.clear()                                             # drops mock_components or the serial driver
    ET.SubElement(hardware, "plugin").text = "mujoco_ros2_control/MujocoSystemInterface"
    for name, value in (("mujoco_model", mjcf), ("headless", headless), ("odom_free_joint_name", "root")):
        ET.SubElement(hardware, "param", name=name).text = value
    return ET.tostring(root, encoding="unicode")
# --8<-- [end:swap]


def setup(context):
    urdf, mjcf, controllers, spawn, headless = (LaunchConfiguration(k).perform(context) for k in
                                                ("urdf", "mjcf", "controllers", "spawn", "headless"))
    text = with_mujoco(open(urdf, encoding="utf-8").read(), mjcf, headless)
    description = {"robot_description": ParameterValue(text, value_type=str)}
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[description, {"use_sim_time": True}]),
        # its own ros2_control_node: it steps MuJoCo and publishes /clock
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both",
             parameters=[{"use_sim_time": True}, controllers],
             remappings=[("~/robot_description", "/robot_description"),
                         ("/diff_drive_controller/cmd_vel_unstamped", "/cmd_vel"),
                         ("/diff_drive_controller/odom", "/odom")],
             on_exit=Shutdown()),
        Node(package="controller_manager", executable="spawner", output="both",
             arguments=[*spawn.split(), "--param-file", controllers]),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, **({"default_value": v} if v is not None else {}))
                              for k, v in (("urdf", None), ("mjcf", None), ("controllers", None),
                                           ("spawn", "joint_state_broadcaster"), ("headless", "true"))]
                             + [OpaqueFunction(function=setup)])
