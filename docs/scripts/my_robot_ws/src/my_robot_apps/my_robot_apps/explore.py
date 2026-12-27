"""Draws the map of an unknown flat alone: goes from frontier to frontier until none is left, then comes home.

    ros2 launch my_robot_bringup slam.launch.py
    ros2 launch my_robot_bringup nav.launch.py slam:=true
    ros2 run my_robot_apps explore --ros-args -p use_sim_time:=true
"""
import math

import numpy as np
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener

from my_robot_apps.grid import distances, frontiers, passable, viewpoints
from my_robot_apps.patrol import pose


# --8<-- [start:map]
class Map:
    """The newest /map and the place of the robot on it, in cells and in metres."""

    def __init__(self, nav):
        self.nav, self.msg, self.tf = nav, None, Buffer()
        self.listener = TransformListener(self.tf, nav)
        keep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        nav.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "msg", m), keep)

    def wait(self):
        while self.msg is None or not self.tf.can_transform("map", "base_footprint", rclpy.time.Time()):
            rclpy.spin_once(self.nav, timeout_sec=0.5)

    def grid(self):
        return np.array(self.msg.data, dtype=np.int8).reshape(self.msg.info.height, self.msg.info.width)

    def robot(self):
        t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def cell(self, x, y):
        i = self.msg.info
        return int((y - i.origin.position.y) / i.resolution), int((x - i.origin.position.x) / i.resolution)

    def metres(self, cell):
        i = self.msg.info
        return i.origin.position.x + (cell[1] + 0.5) * i.resolution, i.origin.position.y + (cell[0] + 0.5) * i.resolution
# --8<-- [end:map]


# --8<-- [start:choose]
def choose(m, bad, radius=0.20, min_size=0.30, reach=0.6):
    """Where to look next, in metres, or None when the map is complete. `bad`: places that did not work out."""
    res, grid = m.msg.info.resolution, m.grid()
    ok = passable(grid, radius / res)
    y, x = m.cell(*m.robot()[:2])
    ok[max(y - 3, 0):y + 4, max(x - 3, 0):x + 4] |= grid[max(y - 3, 0):y + 4, max(x - 3, 0):x + 4] == 0     # the robot may stand close to a wall
    for steps, cell in viewpoints(frontiers(grid, min_size / res), distances(ok, (y, x)), reach / res):
        goal = m.metres(cell)
        if steps * res > 0.25 and all(math.dist(goal, b) > 0.3 for b in bad):
            return goal
    return None
# --8<-- [end:choose]


# --8<-- [start:main]
def main():
    rclpy.init()
    nav = BasicNavigator("explore")
    m, bad = Map(nav), []
    m.wait()
    home, last, metres, start, trips = m.robot(), m.robot(), 0.0, nav.get_clock().now(), 0
    seconds = lambda t: (nav.get_clock().now() - t).nanoseconds / 1e9                                       # noqa: E731
    while goal := choose(m, bad):
        x, y, _ = m.robot()
        if not nav.goToPose(pose(nav, *goal, math.atan2(goal[1] - y, goal[0] - x))):
            rclpy.spin_once(nav, timeout_sec=1.0)                       # Nav2 is still starting
            continue
        trips, began, looked, arrived = trips + 1, nav.get_clock().now(), nav.get_clock().now(), False
        while not nav.isTaskComplete():
            here = m.robot()
            metres, last = metres + math.dist(here[:2], last[:2]), here
            if seconds(looked) > 2.0:                                   # seen enough from here? then do not go all the way
                looked, new = nav.get_clock().now(), choose(m, bad)
                if new is None or math.dist(new, goal) > 0.8 or seconds(began) > 60:
                    arrived = seconds(began) <= 60
                    nav.cancelTask()
        if not arrived and nav.getResult().name != "SUCCEEDED":
            bad.append(goal)
        area = float((m.grid() == 0).sum()) * m.msg.info.resolution ** 2
        nav.info(f"trip {trips}: {area:.1f} m2 free after {metres:.1f} m and {seconds(start):.0f} s")
    nav.info(f"no frontier left, {len(bad)} given up; going home")
    nav.goToPose(pose(nav, *home))
    while not nav.isTaskComplete():
        pass
    rclpy.try_shutdown()
# --8<-- [end:main]


if __name__ == "__main__":
    main()
