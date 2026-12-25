"""Start the LiDAR bridge of repo A twice, for two robots, without touching repo A.

    ros2 launch docs/scripts/two_robots.launch.py                     # by path: no package needed
    ros2 launch docs/scripts/two_robots.launch.py names:=amr1,amr2,amr3
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


# --8<-- [start:group]
def robots(context):
    path = PathJoinSubstitution([FindPackageShare("amr_lidar_bridge"), "launch", "lidar_bridge.launch.py"])
    names = LaunchConfiguration("names").perform(context).split(",")
    return [GroupAction([
        PushRosNamespace(name),                                     # /scan becomes /amr1/scan
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            "udp_port": str(8889 + 10 * i),                         # each robot sends to its own port
            "frame_id": f"{name}/laser_frame",                      # a namespace does not rename frames
        }.items()),
    ]) for i, name in enumerate(names)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("names", default_value="amr1,amr2", description="comma separated robot names"),
        OpaqueFunction(function=robots),
    ])
# --8<-- [end:group]
