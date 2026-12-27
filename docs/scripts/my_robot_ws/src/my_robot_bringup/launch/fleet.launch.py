"""Several copies of my_robot in one world, each under its own name.  ros2 launch my_robot_bringup fleet.launch.py"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

FLEET = {"amr1": (-2.5, -1.5), "amr2": (-1.0, 2.2)}         # name: x, y in the world

# --8<-- [start:topics]
FROM_GAZEBO = {"scan": ("sensor_msgs/msg/LaserScan", "LaserScan"), "odom": ("nav_msgs/msg/Odometry", "Odometry"),
               "tf": ("tf2_msgs/msg/TFMessage", "Pose_V"), "joint_states": ("sensor_msgs/msg/JointState", "Model")}
# --8<-- [end:topics]


# --8<-- [start:robot]
def robot(name, x, y):
    xacro_file = PathJoinSubstitution([FindPackageShare("my_robot_description"), "urdf", "my_robot.urdf.xacro"])
    urdf = Command(["xacro ", xacro_file, f" drive:=plugin prefix:={name}/"])
    rows = [f"/{name}/{topic}@{ros}[ignition.msgs.{gz}" for topic, (ros, gz) in FROM_GAZEBO.items()]
    rows.append(f"/{name}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist")
    one_tree = [(f"/{name}/tf", "/tf"), (f"/{name}/tf_static", "/tf_static")]
    return GroupAction([
        PushRosNamespace(name),                             # topics: /amr1/scan, /amr1/cmd_vel, ...
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                          "frame_prefix": name + "/"}]),    # frames: amr1/base_link, amr1/laser_frame, ...
        Node(package="ros_gz_sim", executable="create",
             arguments=["-topic", f"/{name}/robot_description", "-name", name, "-x", str(x), "-y", str(y), "-z", "0.01"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=rows, remappings=one_tree),
    ])
# --8<-- [end:robot]


def generate_launch_description():
    world = PathJoinSubstitution([FindPackageShare("my_robot_bringup"), "worlds", "apartment.sdf"])
    server = PythonExpression(["'' if '", LaunchConfiguration("gui"), "' == 'true' else '-s '"])
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        SetParameter("use_sim_time", True),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
                                 launch_arguments={"gz_args": ["-r ", server, world]}.items()),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="clock_bridge",
             arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"]),
        *[robot(name, x, y) for name, (x, y) in FLEET.items()],
    ])
