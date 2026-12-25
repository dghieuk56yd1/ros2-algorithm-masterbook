"""Stands between whoever drives (Nav2, keyboard) and the wheels:  cmd_vel_in + scan -> cmd_vel."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool

from my_robot.gate_logic import clearance, limit_twist, speed_limit

# name: (default, smallest, largest, meaning)
PARAMETERS = {
    "half_width": (0.16, 0.0, 1.0, "half width of the corridor to keep clear [m]"),
    "margin": (0.20, 0.0, 2.0, "gap left between the LiDAR and the obstacle [m]"),
    "reaction": (0.35, 0.0, 2.0, "sweep, gate period and motor lag [s]"),
    "decel": (0.5, 0.05, 5.0, "braking deceleration of the robot [m/s^2]"),
    "timeout": (0.5, 0.05, 5.0, "older commands and scans are not trusted [s]"),
}
SLOWED = "slowed by an obstacle"


class SafetyGate(Node):
    # --8<-- [start:init]
    def __init__(self):
        super().__init__("safety_gate")
        self.cmd, self.cmd_time = Twist(), -math.inf
        self.distance, self.scan_time = 0.0, -math.inf
        self.held, self.state = False, ""
        self.declare_all_parameters()

        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, "cmd_vel_in", self.on_cmd, latest)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_service(SetBool, "~/hold", self.on_hold)
        self.create_timer(0.05, self.on_timer)
    # --8<-- [end:init]

    # --8<-- [start:callbacks]
    def on_cmd(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.cmd, self.cmd_time = msg, time.monotonic()  # store and leave

    def on_scan(self, msg):
        self.distance = clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, self.p["half_width"])
        self.scan_time = time.monotonic()

    def on_timer(self):
        now, out = time.monotonic(), Twist()                # out is a stop until proven otherwise
        if self.held:
            state = "held by the operator"
        elif now - self.cmd_time > self.p["timeout"]:
            state = "no fresh command"
        elif now - self.scan_time > self.p["timeout"]:
            state = "no fresh scan"
        else:
            delay = self.p["reaction"] + now - self.scan_time   # the older the scan, the slower
            v_max = speed_limit(self.distance, self.p["margin"], delay, self.p["decel"])
            out.linear.x, out.angular.z = limit_twist(self.cmd.linear.x, self.cmd.angular.z, v_max)
            state = "open" if out.linear.x == self.cmd.linear.x else SLOWED
        if state != self.state:                             # one line per change, not 20 per second
            self.get_logger().info(state)
            self.state = state
        self.pub.publish(out)
    # --8<-- [end:callbacks]

    # --8<-- [start:hold]
    def on_hold(self, request, response):
        self.held = request.data
        response.success, response.message = True, "stopped" if self.held else "released"
        return response
    # --8<-- [end:hold]

    # --8<-- [start:parameters]
    def declare_all_parameters(self):
        self.p = {}
        self.add_on_set_parameters_callback(self.on_parameters)     # first, so it also checks the YAML
        for name, (default, low, high, text) in PARAMETERS.items():
            limits = [FloatingPointRange(from_value=low, to_value=high)]
            self.declare_parameter(name, default, ParameterDescriptor(description=text, floating_point_range=limits))

    def on_parameters(self, changes):
        new = {c.name: c.value for c in changes if c.name in PARAMETERS}
        if new and self.state == SLOWED:                    # a smaller margin now would make the robot leap
            return SetParametersResult(successful=False, reason="not while an obstacle is near")
        self.p.update(new)
        return SetParametersResult(successful=True)
    # --8<-- [end:parameters]


def main():
    rclpy.init()
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
