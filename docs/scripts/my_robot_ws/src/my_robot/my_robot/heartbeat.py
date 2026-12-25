"""The smallest useful node: one timer, one log line."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Heartbeat(Node):
    def __init__(self):
        super().__init__("heartbeat")       # 1. the name seen by "ros2 node list"
        self.count = 0                      # 2. state lives in self
        self.create_timer(1.0, self.on_timer)  # 3. call on_timer every 1.0 s

    def on_timer(self):
        self.count += 1
        self.get_logger().info(f"alive, {self.count} s")


def main():
    rclpy.init()                            # 4. start the ROS 2 client library
    node = Heartbeat()
    try:
        rclpy.spin(node)                    # 5. sleep, wake up, run callbacks, repeat
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                # Ctrl+C, or shutdown from outside
    finally:
        node.destroy_node()
        rclpy.try_shutdown()                # 6. safe even if Ctrl+C already shut it down


if __name__ == "__main__":
    main()
