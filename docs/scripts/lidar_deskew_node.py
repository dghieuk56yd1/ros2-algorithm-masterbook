#!/usr/bin/env python3
"""Chapter 9: ROS 2 Humble node that removes motion distortion from /scan using /odom.

    python3 docs/scripts/lidar_deskew_node.py            # /scan + /odom -> /scan_deskewed

Expects the scan layout of repo A: ray i at angle 2*pi*i/N, stamp = first ray, scan_time = one turn.
The output is stamped at the middle of the turn and is valid as one instantaneous scan.
"""
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

import lidar_scan as c3


# --8<-- [start:node]
class DeskewNode(Node):
    def __init__(self):
        super().__init__("scan_deskew")
        self.mount = [self.declare_parameter(f"laser_{k}", d).value
                      for k, d in zip(("x", "y", "yaw"), c3.MOUNT)]
        self.offset = self.declare_parameter("yaw_offset_deg", 0.0).value       # LIDAR_YAW_OFFSET_DEG
        self.clockwise = self.declare_parameter("clockwise", False).value       # LIDAR_ANGLE_CLOCKWISE
        self.odom, self.scans = deque(maxlen=100), deque(maxlen=5)
        self.pub = self.create_publisher(LaserScan, "scan_deskewed", 5)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2 * np.arctan2(q.z, q.w)
        self.odom.append((Time.from_msg(msg.header.stamp).nanoseconds, p.x, p.y, yaw))
        self.process()

    def on_scan(self, msg):
        self.scans.append(msg)
        self.process()

    def process(self):
        while self.scans and self.odom:
            scan = self.scans[0]
            start = Time.from_msg(scan.header.stamp).nanoseconds
            times = np.array([(o[0] - start) * 1e-9 for o in self.odom])        # 0 = first ray
            if times[-1] < scan.scan_time:
                return                                    # wait for the next /odom sample
            self.scans.popleft()
            if times[0] > 0.0:
                self.get_logger().warning("no /odom at the start of the scan, scan dropped")
                continue
            poses, mid = np.array([o[1:] for o in self.odom]), scan.scan_time / 2
            t = c3.ray_phase(len(scan.ranges), self.offset, self.clockwise) * scan.scan_time
            points = c3.deskew(c3.to_points(np.array(scan.ranges)), t, mid,
                               lambda q: c3.interpolate(q, times, poses), self.mount)
            scan.header.stamp = Time(nanoseconds=start + int(mid * 1e9)).to_msg()
            scan.ranges = c3.to_ranges(points, len(scan.ranges)).astype(np.float32).tolist()
            scan.intensities, scan.time_increment = [], 0.0
            self.pub.publish(scan)
# --8<-- [end:node]


def main():
    rclpy.init()
    try:
        rclpy.spin(DeskewNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
