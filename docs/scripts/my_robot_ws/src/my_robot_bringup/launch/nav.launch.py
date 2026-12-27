"""Drive on a saved map.  ros2 launch my_robot_bringup nav.launch.py [map:=/path/apartment.yaml] [tree:=/path/tree.xml]
slam:=true leaves out the saved map and AMCL, because slam.launch.py gives /map and the TF from map to odom."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare

# --8<-- [start:servers]
# package, executable, remappings. This order is also the order of start-up.
SERVERS = [
    ("nav2_map_server", "map_server", []),
    ("nav2_amcl", "amcl", []),
    ("nav2_planner", "planner_server", []),
    ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_smoother", "smoother_server", []),
    ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_bt_navigator", "bt_navigator", []),
    ("nav2_waypoint_follower", "waypoint_follower", []),
    ("nav2_velocity_smoother", "velocity_smoother", [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", LaunchConfiguration("cmd_out"))]),
]
# --8<-- [end:servers]


def servers(context):
    """The nodes to start. An OpaqueFunction runs when the arguments are known, so plain Python can choose."""
    here, value = FindPackageShare("my_robot_bringup"), LaunchConfiguration
    used = [s for s in SERVERS if value("slam").perform(context) != "true" or s[1] not in ("map_server", "amcl")]
    params = [value("params"), {"yaml_filename": value("map"), "default_nav_to_pose_bt_xml": value("tree")}]
    if value("more").perform(context):
        params.append(value("more"))                              # the later file wins
    return [
        *[Node(package=package, executable=name, name=name, output="screen", remappings=remap, parameters=params)
          for package, name, remap in used],
        # --8<-- [start:manager]
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"autostart": True, "node_names": [name for _, name, _ in used]}]),
        # --8<-- [end:manager]
        Node(package="rviz2", executable="rviz2", condition=IfCondition(value("rviz")),
             arguments=["-d", PathJoinSubstitution([here, "rviz", "nav.rviz"])]),
    ]


def generate_launch_description():
    here = FindPackageShare("my_robot_bringup")
    tree = PathJoinSubstitution([FindPackageShare("nav2_bt_navigator"), "behavior_trees",
                                 "navigate_to_pose_w_replanning_and_recovery.xml"])
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution([here, "maps", "apartment.yaml"])),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution([here, "config", "nav2.yaml"])),
        DeclareLaunchArgument("more", default_value="", description="a second parameter file, such as config/controller_mppi.yaml"),
        DeclareLaunchArgument("tree", default_value=tree),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("cmd_out", default_value="cmd_vel", description="cmd_vel_smoothed when safety.launch.py runs"),
        DeclareLaunchArgument("slam", default_value="false", description="true: slam.launch.py is running, no saved map"),
        DeclareLaunchArgument("rviz", default_value="false"),
        SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
        OpaqueFunction(function=servers),
    ])
