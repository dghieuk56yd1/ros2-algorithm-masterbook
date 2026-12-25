"""Action server: drive a given distance in a straight line, report progress, accept a cancel."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from my_robot_interfaces.action import DriveDistance

DECEL, TOLERANCE, PERIOD, STUCK = 0.3, 0.01, 0.05, 3.0      # [m/s^2], [m], [s], [s]


class DriveDistanceServer(Node):
    # --8<-- [start:init]
    def __init__(self):
        super().__init__("drive_distance")
        self.pose, self.busy = None, False
        self.pub = self.create_publisher(Twist, "cmd_vel_in", 1)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.server = ActionServer(
            self, DriveDistance, "drive_distance", self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())         # a cancel must get in while execute() runs
    # --8<-- [end:init]

    def on_odom(self, msg):
        self.pose = msg.pose.pose.position.x, msg.pose.pose.position.y

    # --8<-- [start:goal]
    def on_goal(self, goal):
        valid = math.isfinite(goal.distance) and 0 < goal.speed <= 0.4 and self.pose is not None
        if self.busy or not valid:
            return GoalResponse.REJECT                      # say no now, not half way
        self.busy = True
        return GoalResponse.ACCEPT
    # --8<-- [end:goal]

    # --8<-- [start:execute]
    def execute(self, handle):
        goal, start = handle.request, self.pose
        result, feedback = DriveDistance.Result(), DriveDistance.Feedback()
        best, best_time = 0.0, time.monotonic()
        try:
            while rclpy.ok():
                travelled = math.dist(self.pose, start)
                left = abs(goal.distance) - travelled
                result.travelled = feedback.travelled = travelled
                if left <= TOLERANCE:
                    handle.succeed()
                    return result
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
                if travelled > best + TOLERANCE:
                    best, best_time = travelled, time.monotonic()
                elif time.monotonic() - best_time > STUCK:
                    handle.abort()                          # blocked, or odometry died
                    return result
                cmd = Twist()
                cmd.linear.x = math.copysign(min(goal.speed, math.sqrt(2 * DECEL * left)), goal.distance)
                self.pub.publish(cmd)
                handle.publish_feedback(feedback)
                time.sleep(PERIOD)
            return result
        finally:                                            # every way out ends with a stop
            if rclpy.ok():                                  # after Ctrl+C nothing can be sent any more
                self.pub.publish(Twist())
            self.busy = False
    # --8<-- [end:execute]


def main():
    rclpy.init()
    node, executor = DriveDistanceServer(), MultiThreadedExecutor(num_threads=3)
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()                                 # waits for execute() to leave
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
