"""Drives a square on odometry alone and says where the odometry thinks it ended. Compare with a tape measure, or with the simulator.

    ros2 run my_robot_apps square --ros-args -p side:=1.0 -p laps:=1 -p clockwise:=false
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


# --8<-- [start:logic]
def wrap(a):
    """The same angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def slow_down(left, top, decel, least):
    """Speed at which the robot can still stop within `left`: v = sqrt(2 a d), never under `least` so that it arrives."""
    return max(min(top, math.sqrt(2 * decel * max(left, 0.0))), least)
# --8<-- [end:logic]


# --8<-- [start:node]
class Square(Node):
    def __init__(self):
        super().__init__("square")
        self.side = self.declare_parameter("side", 1.0).value                     # m
        self.laps = self.declare_parameter("laps", 1).value
        self.sign = -1 if self.declare_parameter("clockwise", False).value else 1
        self.pose = None
        self.pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.05)

    def forward(self, heading):
        x0, y0, _ = self.pose
        while (left := self.side - math.hypot(self.pose[0] - x0, self.pose[1] - y0)) > 0.002:
            self.send(slow_down(left, 0.25, 0.3, 0.02), 2.0 * wrap(heading - self.pose[2]))      # keeps the heading on the way

    def turn(self, heading):
        while abs(left := wrap(heading - self.pose[2])) > 0.004:
            self.send(0.0, math.copysign(slow_down(abs(left), 1.0, 1.5, 0.05), left))

    def run(self):
        while self.pose is None:
            rclpy.spin_once(self)
        x0, y0, yaw0 = self.pose
        for k in range(4 * self.laps):
            self.forward(wrap(yaw0 + self.sign * k * math.pi / 2))
            self.turn(wrap(yaw0 + self.sign * (k + 1) * math.pi / 2))
        for _ in range(20):
            self.send()
        x, y, yaw = self.pose
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0)
        self.get_logger().info(f"odometry says: {dx:+.3f} m, {dy:+.3f} m, {math.degrees(wrap(yaw - yaw0)):+.2f} deg from the start")
# --8<-- [end:node]


def main():
    rclpy.init()
    node = Square()
    try:
        node.run()
    finally:
        node.send()                                                               # also after Ctrl+C
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
