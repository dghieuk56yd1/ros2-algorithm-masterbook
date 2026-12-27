"""Watches the sensors and the battery:  scan, odom, battery -> stop, health, speed_limit, /diagnostics."""
import math
import time

import diagnostic_updater
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool

from my_robot_apps.health_logic import OK, SLOW, STOP, Latch, Rules, judge
from my_robot_interfaces.msg import Health

TO_DIAGNOSTICS = {OK: DiagnosticStatus.OK, SLOW: DiagnosticStatus.WARN, STOP: DiagnosticStatus.ERROR}


class HealthMonitor(Node):
    def __init__(self):
        super().__init__("health_monitor")
        self.rules = Rules(**{name: self.declare_parameter(name, value).value for name, value in vars(Rules()).items()})
        self.latch, self.sent = Latch(), None
        self.scan_time = self.odom_time = -math.inf
        self.volts, self.reasons = None, []
        # --8<-- [start:watch]
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "battery", self.on_battery, qos_profile_sensor_data)
        self.pub = self.create_publisher(Health, "health", 10)
        self.limit = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self.stop = self.create_publisher(Bool, "stop", 1)  # the lock of twist_mux
        self.create_timer(0.1, self.on_timer)
        # --8<-- [end:watch]
        # --8<-- [start:updater]
        self.updater = diagnostic_updater.Updater(self)     # publishes /diagnostics once a second
        self.updater.setHardwareID("my_robot")
        self.updater.add("drive permission", self.report)
        # --8<-- [end:updater]

    def on_scan(self, _):
        self.scan_time = time.monotonic()

    def on_odom(self, _):
        self.odom_time = time.monotonic()

    def on_battery(self, msg):
        self.volts = msg.voltage

    # --8<-- [start:timer]
    def on_timer(self):
        now = time.monotonic()
        level, _, reasons = judge(self.rules, now - self.scan_time, now - self.odom_time, self.volts)
        level = self.latch.update(level, now)
        self.stop.publish(Bool(data=level == STOP))         # ten times a second: silence also locks the wheels
        self.reasons = reasons or (["waiting for calm"] if level != OK else [])
        if self.sent and level == self.sent[0] and now - self.sent[1] < 1.0:
            return                                          # nothing new and the last message is fresh
        if not self.sent or level != self.sent[0]:
            self.get_logger().info(f"{['OK', 'SLOW', 'STOP'][level]} {'; '.join(self.reasons)}")
        speed = {OK: self.rules.full_speed, SLOW: self.rules.slow_speed, STOP: 0.0}[level]
        out = Health(level=level, speed_limit=speed, reasons=self.reasons)
        out.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)
        if level != STOP:                                   # for Nav2 a limit of 0 means "no limit", so never send 0
            self.limit.publish(SpeedLimit(percentage=False, speed_limit=speed))
        self.sent = level, now
    # --8<-- [end:timer]

    # --8<-- [start:report]
    def report(self, stat):
        stat.summary(TO_DIAGNOSTICS[self.latch.level], "; ".join(self.reasons) or "fit to drive")
        stat.add("scan age [s]", f"{time.monotonic() - self.scan_time:.2f}")
        stat.add("odom age [s]", f"{time.monotonic() - self.odom_time:.2f}")
        stat.add("battery [V]", "no gauge" if self.volts is None else f"{self.volts:.1f}")
        return stat
    # --8<-- [end:report]


def main():
    rclpy.init()
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
