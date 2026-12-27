"""Sweeps the floor of a known map in straight strips, and says how much of it was covered.

    ros2 run my_robot_apps clean --ros-args -p use_sim_time:=true -p width:=0.30
"""
import math

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Path

from my_robot_apps.explore import Map
from my_robot_apps.grid import covered, distances, next_strip, passable, strips
from my_robot_apps.patrol import pose


# --8<-- [start:line]
def line(nav, a, b, step=0.05):
    """A straight path from a to b, one pose every `step` metres, for the controller alone."""
    n, yaw = max(int(math.dist(a, b) / step), 1), math.atan2(b[1] - a[1], b[0] - a[0])
    path = Path()
    path.header.frame_id = "map"
    path.poses = [pose(nav, a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, yaw) for i in range(n + 1)]
    return path
# --8<-- [end:line]


# --8<-- [start:main]
def main():
    rclpy.init()
    nav = BasicNavigator("clean")
    width = nav.declare_parameter("width", 0.30).value                  # m, of the brush
    overlap = nav.declare_parameter("overlap", 0.15).value              # part of the brush that goes over the strip before
    clearance = nav.declare_parameter("clearance", 0.27).value          # m between the middle of the robot and a wall: its farthest corner and one cell of the map
    m = Map(nav)
    m.wait()
    nav.waitUntilNav2Active()
    res, trace = m.msg.info.resolution, []
    ok = passable(m.grid(), clearance / res)
    ok &= distances(ok, m.cell(*m.robot()[:2])) >= 0                    # leave out what nobody can reach
    todo = strips(ok, max(round((1 - overlap) * width / res), 1), 0.3 / res)
    nav.info(f"{len(todo)} strips, {ok.sum() * res * res:.1f} m2 where the robot fits")

    def drive():
        while not nav.isTaskComplete():
            trace.append(m.cell(*m.robot()[:2]))
        return nav.getResult() == TaskResult.SUCCEEDED

    start, total, failed = nav.get_clock().now(), len(todo), 0
    while todo:
        found = next_strip(todo, ok, m.cell(*m.robot()[:2]))
        if found is None:
            break
        _, strip, flip = found
        todo.remove(strip)
        a, b = m.metres(strip[:2]), m.metres((strip[0], strip[2]))
        a, b = (b, a) if flip else (a, b)
        nav.goToPose(pose(nav, *a, math.atan2(b[1] - a[1], b[0] - a[0])))
        good = drive() and nav.followPath(line(nav, a, b)) and drive()
        failed += not good
        seconds = (nav.get_clock().now() - start).nanoseconds / 1e9
        nav.info(f"{total - len(todo)}/{total}: {100 * covered(ok, trace, width / 2 / res):.0f} % after {seconds:.0f} s, {failed} failed")
    rclpy.try_shutdown()
# --8<-- [end:main]


if __name__ == "__main__":
    main()
