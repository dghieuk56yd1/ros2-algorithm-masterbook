"""The check before every drive: asks each part one question and says GO or NO-GO.

    ros2 run my_robot_apps preflight            # exit code 0 only when everything passed
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class Preflight(Node):
    def __init__(self):
        super().__init__("preflight")
        self.stamps = {"scan": [], "odom": []}              # (arrival, stamp) in s
        self.last = {}
        every = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)       # we count: keep them all
        self.create_subscription(LaserScan, "scan", lambda m: self.keep("scan", m), every)
        self.create_subscription(Odometry, "odom", lambda m: self.keep("odom", m), every)
        self.create_subscription(Twist, "cmd_vel", lambda m: self.last.update(cmd_vel=m), 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def keep(self, name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.stamps[name].append((self.get_clock().now().nanoseconds / 1e9, stamp))
        self.last[name] = msg

    # --8<-- [start:checks]
    def checks(self):
        """Yields (question, passed, what was seen)."""
        for name, wanted in (("scan", 8.0), ("odom", 30.0)):
            got = self.stamps[name]
            rate = (len(got) - 1) / max(got[-1][1] - got[0][1], 1e-9) if len(got) > 1 else 0.0     # from the stamps
            yield f"/{name} at {wanted:.0f} Hz or more", rate >= wanted, f"{rate:.1f} Hz"
            now = self.get_clock().now().nanoseconds / 1e9
            late = max([abs(t - stamp) for t, stamp in got] + [now - got[-1][0]]) if got else float("inf")
            yield f"/{name} has the right time", late < 0.3, f"off by at most {late:.2f} s"
        scan = self.last.get("scan")
        hits = sum(scan.range_min <= r <= scan.range_max for r in scan.ranges) / len(scan.ranges) if scan else 0
        yield "half of the LiDAR rays come back", hits > 0.5, f"{100 * hits:.0f} %"
        for child in ("base_footprint", scan.header.frame_id if scan else "laser_frame"):
            try:
                self.tf.lookup_transform("odom", child, rclpy.time.Time())
                yield f"odom -> {child}", True, "found"
            except TransformException as error:
                yield f"odom -> {child}", False, str(error)
        cmd, odom = self.last.get("cmd_vel", Twist()), self.last.get("odom", Odometry())
        yield "nobody is driving", abs(cmd.linear.x) + abs(cmd.angular.z) < 1e-3, f"v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}"
        speed = odom.twist.twist.linear.x
        yield "the robot stands still", abs(speed) < 0.01, f"{speed:.3f} m/s"
        drivers = [i.node_name for i in self.get_publishers_info_by_topic("cmd_vel")]
        yield "one node at most owns /cmd_vel", len(drivers) <= 1, ", ".join(drivers) or "none"
    # --8<-- [end:checks]


def main():
    rclpy.init()
    node = Preflight()
    executor = SingleThreadedExecutor()                     # one for the whole run: rclpy.spin_once builds a new one each time
    executor.add_node(node)
    end = time.monotonic() + 1.0
    while time.monotonic() < end:                           # discovery and /clock first
        executor.spin_once(timeout_sec=0.05)
    node.stamps = {"scan": [], "odom": []}
    start = time.monotonic()
    while time.monotonic() - start < 3.0:
        executor.spin_once(timeout_sec=0.05)
    results = list(node.checks())
    for question, passed, seen in results:
        print(f"{'PASS' if passed else 'FAIL'}  {question:36} {seen}")
    good = all(passed for _, passed, _ in results)
    print("GO" if good else "NO-GO")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if good else 1)


if __name__ == "__main__":
    main()
