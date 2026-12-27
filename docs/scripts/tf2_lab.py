#!/usr/bin/env python3
"""TF2 from both sides: one node says where the robot is, another asks where a LiDAR point lies in the room.

    python3 docs/scripts/tf2_lab.py say                     # terminal 1
    python3 docs/scripts/tf2_lab.py ask                     # terminal 2, asks for the time of the measurement
    python3 docs/scripts/tf2_lab.py ask now                 # asks for now() and shows why that fails
"""
import math
import sys

import rclpy
import tf2_geometry_msgs  # noqa: F401  (teaches Buffer.transform about PointStamped)
from geometry_msgs.msg import PointStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener


# --8<-- [start:edge]
def edge(parent, child, stamp, x=0.0, y=0.0, z=0.0, yaw=0.0):
    """One edge of the tree: where `child` stands in `parent`."""
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t
# --8<-- [end:edge]


# --8<-- [start:say]
class Say(Node):
    """Pretends to drive a circle: 0.3 m/s, 0.5 rad/s, so a radius of 0.6 m."""

    def __init__(self):
        super().__init__("tf2_say")
        self.fixed = StaticTransformBroadcaster(self)       # sent once, kept for everybody who comes later
        self.moving = TransformBroadcaster(self)
        now = self.get_clock().now()
        self.fixed.sendTransform(edge("base_footprint", "laser_frame", now.to_msg(), x=0.128, z=0.1475))
        self.start = now
        self.create_timer(1 / 30, self.on_timer)

    def on_timer(self):
        now = self.get_clock().now()
        yaw = 0.5 * (now - self.start).nanoseconds / 1e9
        x, y = 0.6 * math.sin(yaw), 0.6 * (1 - math.cos(yaw))
        self.moving.sendTransform(edge("odom", "base_footprint", now.to_msg(), x, y, yaw=yaw))
# --8<-- [end:say]


# --8<-- [start:ask]
class Ask(Node):
    def __init__(self, ask_now):
        super().__init__("tf2_ask")
        self.ask_now = ask_now
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.buffer, self)    # fills the buffer from /tf and /tf_static
        self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        point = PointStamped()                              # what a LiDAR saw 0.1 s ago, 2 m straight ahead
        point.header.frame_id = "laser_frame"
        measured = self.get_clock().now() - Duration(seconds=0.0 if self.ask_now else 0.1)
        point.header.stamp = measured.to_msg()
        point.point.x = 2.0
        try:
            p = self.buffer.transform(point, "odom").point
            self.get_logger().info(f"the point lies at x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} in odom")
        except TransformException as error:
            self.get_logger().warn(str(error))
        try:
            t = self.buffer.lookup_transform("odom", "base_footprint", Time())      # Time() = the newest there is
            age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e6
            self.get_logger().info(f"the robot was at x={t.transform.translation.x:.3f} y={t.transform.translation.y:.3f}, {age:.0f} ms ago")
        except TransformException as error:
            self.get_logger().warn(str(error))
# --8<-- [end:ask]


def main():
    role = sys.argv[1:2]
    if role not in (["say"], ["ask"]):
        sys.exit(__doc__)
    rclpy.init()
    node = Say() if role == ["say"] else Ask("now" in sys.argv)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
