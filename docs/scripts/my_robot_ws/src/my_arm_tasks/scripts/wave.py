#!/usr/bin/env python3
"""Sends one trajectory to arm_controller, no MoveIt, and reports how closely the arm followed it.

    ros2 launch my_arm_description arm.launch.py        # terminal 1
    ros2 run my_arm_tasks wave.py [--smooth]            # terminal 2
"""
import math
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f"joint{i}" for i in range(1, 6)]
READY = [0.0, 0.0, 1.38, 0.0, 1.45]


# --8<-- [start:smooth]
def with_speeds(points):
    """(time, angles) -> (time, angles, speeds): at rest at both ends, in between the mean slope of the two neighbours."""
    out = []
    for k, (t, q) in enumerate(points):
        before, after = points[max(k - 1, 0)], points[min(k + 1, len(points) - 1)]
        at_an_end = k in (0, len(points) - 1)
        out.append((t, q, [0.0 if at_an_end else (b - a) / (after[0] - before[0]) for a, b in zip(before[1], after[1])]))
    return out
# --8<-- [end:smooth]


class Wave(Node):
    def __init__(self):
        super().__init__("wave")
        self.client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.worst = 0.0

    # --8<-- [start:send]
    def send(self, points):
        """points: a list of (time in s, five angles in rad[, five speeds in rad/s]). Returns the result of the action."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for t, angles, *speeds in points:
            stamp = Duration(sec=int(t), nanosec=round((t % 1) * 1e9))
            goal.trajectory.points.append(JointTrajectoryPoint(positions=angles, velocities=speeds[0] if speeds else [], time_from_start=stamp))
        self.client.wait_for_server()
        accepted = self.wait(self.client.send_goal_async(goal, feedback_callback=self.feedback))
        if not accepted.accepted:
            raise SystemExit("the controller refused the trajectory: look at its own terminal for the reason")
        return self.wait(accepted.get_result_async()).result

    def feedback(self, message):
        self.worst = max(self.worst, *(abs(e) for e in message.feedback.error.positions))
    # --8<-- [end:send]

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()


def main():
    rclpy.init()
    node = Wave()
    left, right = READY.copy(), READY.copy()
    left[0], right[0] = 0.8, -0.8
    points = [(2.0, READY)] + [(3.0 + k, left if k % 2 == 0 else right) for k in range(4)] + [(8.0, READY)]
    result = node.send(with_speeds(points) if "--smooth" in sys.argv else points)
    node.get_logger().info(f"error_code {result.error_code} {result.error_string!r}, worst error on the way {math.degrees(node.worst):.2f} deg")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
