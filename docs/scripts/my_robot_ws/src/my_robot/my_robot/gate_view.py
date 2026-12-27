"""Draws in RViz what the safety gate sees.   ros2 run my_robot gate_view   -> /gate_view (MarkerArray)"""
import math

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from my_robot.gate_logic import clearance, speed_limit
from my_robot.safety_gate import PARAMETERS

GREEN, ORANGE, RED, WHITE = (0.2, 0.8, 0.3), (1.0, 0.6, 0.1), (0.9, 0.1, 0.1), (1.0, 1.0, 1.0)
LOOK = 2.0                                                  # m, how far the lane is drawn


# --8<-- [start:marker]
def marker(header, number, kind, colour, size, x=0.0, z=0.0, alpha=1.0):
    """One marker with everything filled in that makes RViz show nothing when it is forgotten."""
    m = Marker(header=header, ns="gate", id=number, type=kind, action=Marker.ADD)
    m.pose.position.x, m.pose.position.z = float(x), float(z)
    m.pose.orientation.w = 1.0                              # all zeros is not a rotation
    m.scale.x, m.scale.y, m.scale.z = (float(s) for s in size)     # 0 would be invisible
    m.color.r, m.color.g, m.color.b, m.color.a = *colour, alpha    # alpha 0 too
    return m
# --8<-- [end:marker]


# --8<-- [start:scene]
def scene(header, distance, v, v_max, half_width):
    """The free lane, a bar where the obstacle is, an arrow for the speed, and the numbers."""
    colour = RED if v_max == 0.0 else ORANGE if v_max < 0.3 else GREEN
    length = max(0.01, min(distance, LOOK))
    lane = marker(header, 0, Marker.CUBE, colour, (length, 2 * half_width, 0.01), x=length / 2, alpha=0.4)
    bar = marker(header, 1, Marker.CUBE, RED, (0.02, 2 * half_width, 0.15), x=distance if distance < LOOK else 0.0)
    if distance >= LOOK:
        bar.action = Marker.DELETE                          # nothing there: take the old one away
    arrow = marker(header, 2, Marker.ARROW, WHITE, (0.03, 0.06, 0.08))
    arrow.points = [Point(z=0.05), Point(x=float(v), z=0.05)]      # 1 m of arrow is 1 m/s
    if abs(v) < 0.01:
        arrow.action = Marker.DELETE
    text = marker(header, 3, Marker.TEXT_VIEW_FACING, WHITE, (0, 0, 0.10), z=0.35)
    text.text = f"{distance:.2f}m\n{v:.2f}m/s"               # no spaces: RViz makes them very wide
    return MarkerArray(markers=[lane, bar, arrow, text])
# --8<-- [end:scene]


class GateView(Node):
    def __init__(self):
        super().__init__("gate_view")
        self.p = {name: self.declare_parameter(name, default).value for name, (default, *_) in PARAMETERS.items()}
        self.v = 0.0
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 1)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(MarkerArray, "gate_view", 1)

    def on_cmd(self, msg):
        self.v = msg.linear.x

    # --8<-- [start:scan]
    def on_scan(self, msg):
        p = self.p
        distance = clearance(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, p["half_width"])
        v_max = speed_limit(distance, p["margin"], p["reaction"], p["decel"])
        self.pub.publish(scene(msg.header, distance, self.v, v_max, p["half_width"]))      # same frame, same time as the scan
    # --8<-- [end:scan]


def main():
    rclpy.init()
    node = GateView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
