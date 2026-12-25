"""Answer to the exercise: say so when the robot is told to move but does not."""
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool


class StuckDetector(Node):
    def __init__(self):
        super().__init__("stuck_detector")
        self.after = self.declare_parameter("after", 1.0).value                 # [s]
        self.min_cmd = self.declare_parameter("min_cmd", 0.05).value            # [m/s]
        self.min_speed = self.declare_parameter("min_speed", 0.02).value        # [m/s]
        self.wanted, self.wanted_time, self.speed, self.since = 0.0, 0.0, 0.0, None
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, latest)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(Bool, "~/stuck", 1)
        self.create_timer(0.1, self.on_timer)

    def on_cmd(self, msg):
        self.wanted, self.wanted_time = msg.linear.x, time.monotonic()

    def on_odom(self, msg):
        self.speed = msg.twist.twist.linear.x

    def on_timer(self):
        now = time.monotonic()
        told = abs(self.wanted) > self.min_cmd and now - self.wanted_time < 0.5
        if not told or abs(self.speed) > self.min_speed:
            self.since = None
        elif self.since is None:
            self.since = now
        self.pub.publish(Bool(data=self.since is not None and now - self.since > self.after))


def main():
    rclpy.init()
    node = StuckDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
