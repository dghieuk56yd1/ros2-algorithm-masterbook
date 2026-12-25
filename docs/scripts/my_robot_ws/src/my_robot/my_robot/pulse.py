"""Drive straight for a while, then stop: a publisher and a timer."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

SPEED, SECONDS, RATE = 0.2, 5.0, 10.0       # [m/s], [s], [Hz]


class Pulse(Node):
    def __init__(self):
        super().__init__("pulse")
        self.pub = self.create_publisher(Twist, "cmd_vel_in", 10)
        self.sent = 0
        self.create_timer(1 / RATE, self.on_timer)

    def on_timer(self):
        msg = Twist()                       # every field starts at 0.0
        if self.sent < SECONDS * RATE:
            msg.linear.x = SPEED
        self.pub.publish(msg)
        self.sent += 1
        if self.sent == SECONDS * RATE + 5:  # five zeros: one lost message does not matter
            self.get_logger().info("done")
            raise SystemExit


def main():
    rclpy.init()
    node = Pulse()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
