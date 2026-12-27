"""Visits the named spots of a map, one after the other, and tells how each trip went.

    ros2 run my_robot_apps patrol --ros-args -p route:="[kitchen, bedroom, sofa]"
"""
import math
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformException, TransformListener

from my_robot_interfaces.srv import SaveSpot


# --8<-- [start:pose]
def pose(nav, x, y, yaw):
    """A place on the map, facing `yaw` [rad]."""
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p
# --8<-- [end:pose]


# --8<-- [start:visit]
def visit(nav, name, spot, limit):
    """Goes to one spot. Returns True when the robot got there within `limit` seconds."""
    if not nav.goToPose(pose(nav, *spot)):
        nav.error(f"{name}: refused")
        return False
    start = nav.get_clock().now()
    while not nav.isTaskComplete():                         # waits at most 0.1 s each time
        used = (nav.get_clock().now() - start).nanoseconds / 1e9
        if used > limit:
            nav.warn(f"{name}: {used:.0f} s, giving up")
            nav.cancelTask()
    result, feedback = nav.getResult(), nav.getFeedback()
    used = (nav.get_clock().now() - start).nanoseconds / 1e9
    recoveries = feedback.number_of_recoveries if feedback else 0
    nav.info(f"{name}: {result.name}, {used:.1f} s, {recoveries} recoveries")
    return result == TaskResult.SUCCEEDED
# --8<-- [end:visit]


# --8<-- [start:save]
class SpotBook:
    """Remembers where the robot stands under a name, in a YAML file."""

    def __init__(self, nav, path):
        self.nav, self.path = nav, Path(path)
        self.spots = yaml.safe_load(self.path.read_text()) if self.path.exists() else {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, nav)
        nav.create_service(SaveSpot, "save_spot", self.on_save)

    def on_save(self, request, response):
        if not request.name:
            response.ok, response.message = False, "a spot needs a name"
            return response
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        except TransformException as error:                 # not localized yet: say so, do not store a guess
            response.ok, response.message = False, str(error)
            return response
        spot = [round(t.translation.x, 3), round(t.translation.y, 3), round(2 * math.atan2(t.rotation.z, t.rotation.w), 3)]
        self.spots[request.name] = spot
        self.path.write_text(yaml.safe_dump(self.spots))
        response.ok, response.message = True, f"{request.name}: {spot}"
        return response
# --8<-- [end:save]


def main():
    rclpy.init()
    nav = BasicNavigator()
    default = get_package_share_directory("my_robot_apps") + "/config/spots.yaml"
    book = SpotBook(nav, nav.declare_parameter("spots_file", default).value)
    route = nav.declare_parameter("route", ["kitchen", "bedroom", "sofa"]).value
    stay = nav.declare_parameter("stay", False).value
    limit = nav.declare_parameter("time_limit", 90.0).value
    # --8<-- [start:main]
    try:
        nav.waitUntilNav2Active()
        reached = [name for name in route if name in book.spots and visit(nav, name, book.spots[name], limit)]
        nav.info(f"reached {len(reached)} of {len(route)}: {', '.join(reached) or 'none'}")
        while rclpy.ok() and stay:                         # keep /save_spot open
            rclpy.spin_once(nav, timeout_sec=0.2)
    except KeyboardInterrupt:
        nav.cancelTask()                                    # Ctrl+C must stop the robot, not only this program
    # --8<-- [end:main]
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
