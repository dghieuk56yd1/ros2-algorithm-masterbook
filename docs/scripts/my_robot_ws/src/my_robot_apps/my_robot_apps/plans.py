"""Asks several planners for the same path, without driving, and compares the answers.

    ros2 run my_robot_apps plans --ros-args -p use_sim_time:=true -p planners:="[GridBased, Smac2D, Hybrid]" -p goal:="[5.4, 3.2, 1.57]"
"""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.action import ActionClient

from my_robot_apps.explore import Map
from my_robot_apps.grid import measure
from my_robot_apps.patrol import pose


def main():
    rclpy.init()
    nav = BasicNavigator("plans")
    planners = nav.declare_parameter("planners", ["GridBased", "Smac2D", "Hybrid"]).value
    goal = nav.declare_parameter("goal", [5.4, 3.2, 1.57]).value
    m = Map(nav)
    m.wait()
    nav.waitUntilNav2Active()
    walls = np.array([m.metres(c) for c in np.argwhere(m.grid() > 50)])
    client = ActionClient(nav, ComputePathToPose, "compute_path_to_pose")
    client.wait_for_server()
    # --8<-- [start:ask]
    for name in planners:
        times = []
        for _ in range(5):
            sent = client.send_goal_async(ComputePathToPose.Goal(goal=pose(nav, *goal), planner_id=name))
            rclpy.spin_until_future_complete(nav, sent)
            answer = sent.result().get_result_async()
            rclpy.spin_until_future_complete(nav, answer)
            if answer.result().status != GoalStatus.STATUS_SUCCEEDED:
                break
            path, t = answer.result().result.path, answer.result().result.planning_time
            times.append(1000 * (t.sec + t.nanosec / 1e9))
        if len(times) < 5:
            nav.warn(f"{name}: no path")
            continue
        length, turn, gap = measure(np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses]), walls)
        nav.info(f"{name}: {sorted(times)[2]:.0f} ms, {length:.2f} m, turns {math.degrees(turn):.0f} deg, {gap:.2f} m from the nearest wall")
    # --8<-- [end:ask]
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
