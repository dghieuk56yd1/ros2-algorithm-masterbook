"""Drives through a list of points measured by the odometry, so that a map can be drawn without a keyboard.

It does not look at the LiDAR: use it in the simulated apartment only.
    ros2 run my_robot_apps tour
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# metres, seen from the place where the robot was put down; ends where it began, so that the loop closes
APARTMENT = [(1.5, 0.0), (1.8, 1.3), (-0.2, 1.7), (-0.2, 3.7), (1.8, 3.7), (1.9, 2.5), (3.0, 2.5), (3.2, 3.4),
             (5.2, 3.3), (5.2, 0.6), (3.2, 0.5), (3.2, -0.6), (3.3, 0.6), (5.2, 0.7), (5.2, 3.3), (3.2, 3.4),
             (3.0, 2.5), (1.9, 2.5), (1.8, 1.3), (0.8, 0.0), (0.0, 0.0)]


# --8<-- [start:steer]
def steer(x, y, yaw, target, v_max=0.3, w_max=1.0):
    """Turn towards the target first, then drive to it. Returns v, w."""
    dx, dy = target[0] - x, target[1] - y
    error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
    w = max(-w_max, min(w_max, 2.0 * error))
    v = v_max * max(0.0, math.cos(error)) ** 4              # almost nothing while it points elsewhere
    return min(v, 0.8 * math.hypot(dx, dy) + 0.05), w
# --8<-- [end:steer]


class Tour(Node):
    def __init__(self):
        super().__init__("tour")
        self.points, self.start = list(APARTMENT), None
        self.pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.points and math.hypot(self.points[0][0] - p.x, self.points[0][1] - p.y) < 0.12:
            self.points.pop(0)
            self.get_logger().info(f"{len(self.points)} points to go")
        out = Twist()
        if self.points:
            out.linear.x, out.angular.z = steer(p.x, p.y, yaw, self.points[0])
        self.pub.publish(out)
        if not self.points:
            raise SystemExit


def main():
    rclpy.init()
    node = Tour()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
