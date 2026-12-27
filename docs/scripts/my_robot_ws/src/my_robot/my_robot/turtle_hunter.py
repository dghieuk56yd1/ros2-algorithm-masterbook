"""turtle1 catches the turtles that keep appearing.  ros2 launch my_robot hunt.launch.py"""
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim.msg import Pose
from turtlesim.srv import Kill, Spawn

from my_robot.chase import nearest, steer


# --8<-- [start:hunter]
class TurtleHunter(Node):
    def __init__(self):
        super().__init__("turtle_hunter")
        self.reach = self.declare_parameter("reach", 0.5).value                 # m, near enough to catch
        self.at_most = self.declare_parameter("at_most", 5).value               # turtles waiting at the same time
        self.random = random.Random(self.declare_parameter("seed", 1).value)
        self.pose, self.prey, self.caught = None, {}, 0
        self.create_subscription(Pose, "turtle1/pose", self.on_pose, 10)
        self.pub = self.create_publisher(Twist, "turtle1/cmd_vel", 10)
        self.spawn = self.create_client(Spawn, "spawn")
        self.kill = self.create_client(Kill, "kill")
        self.create_timer(self.declare_parameter("every", 1.5).value, self.on_spawn_timer)
        self.create_timer(0.05, self.on_chase_timer)

    def on_pose(self, msg):
        self.pose = (msg.x, msg.y, msg.theta)

    def on_spawn_timer(self):
        if len(self.prey) >= self.at_most or not self.spawn.service_is_ready():
            return
        x, y = self.random.uniform(1.0, 10.0), self.random.uniform(1.0, 10.0)
        answer = self.spawn.call_async(Spawn.Request(x=x, y=y, theta=self.random.uniform(-math.pi, math.pi)))
        answer.add_done_callback(lambda a: self.prey.update({a.result().name: (x, y)}))      # only now does it exist

    def on_chase_timer(self):
        name = nearest(self.pose, self.prey) if self.pose else None
        if name is None:
            self.pub.publish(Twist())                                           # nothing to do: stand still
            return
        v, w, distance = steer(self.pose, self.prey[name])
        if distance < self.reach:
            del self.prey[name]                                                 # first, or the next tick would kill it twice
            self.kill.call_async(Kill.Request(name=name))
            self.caught += 1
            self.get_logger().info(f"caught {name}, {self.caught} so far, {len(self.prey)} waiting")
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)
# --8<-- [end:hunter]


def main():
    rclpy.init()
    node = TurtleHunter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
