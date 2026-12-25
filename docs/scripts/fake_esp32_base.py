#!/usr/bin/env python3
"""A stand-in for the ESP32 of repo A, to practise the ROS 2 command line without hardware.

Same node name, topics, types, QoS and frames as firmware_esp32/src/microros_task.cpp, and the same
"AMRL" UDP packets on port 8889, so the real lidar_bridge of repo A turns them into /scan:

    ros2 launch amr_bringup bringup.launch.py agent:=none rviz:=false     # terminal 1
    python3 docs/scripts/fake_esp32_base.py                               # terminal 2

Add "--ros-args -p fault:=<name>" to practise finding a fault. Try not to read FAULTS first.
Without the workspace of repo A, add "--ros-args -p direct_scan:=true": this node then publishes /scan itself.
"""
import math
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from tf2_msgs.msg import TFMessage

FAULTS = {
    "none": "healthy robot",
    "a": "stamps 2 s in the future",
    "b": "odometry at 6 Hz instead of 30 Hz",
    "c": "no odom -> base_footprint transform",
    "d": "half of the LiDAR packets are lost",
}
RADIUS, SEPARATION = 0.055, 0.223                               # WHEEL_RADIUS_M, WHEEL_SEPARATION_M
CMD_TIMEOUT = 0.5                                               # CMD_VEL_TIMEOUT_MS
ROOM = (-2.0, 4.0, -1.5, 2.5)                                   # walls: x_min, x_max, y_min, y_max [m]
HEADER = struct.Struct("<4sBBHIQfffffHH")


def wall_distance(x, y, angle):
    """Distance from (x, y) to the wall of the rectangular ROOM seen along `angle`."""
    c, s = math.cos(angle), math.sin(angle)
    to_x = ((ROOM[1] if c > 0 else ROOM[0]) - x) / c if abs(c) > 1e-9 else math.inf
    to_y = ((ROOM[3] if s > 0 else ROOM[2]) - y) / s if abs(s) > 1e-9 else math.inf
    return min(to_x, to_y)


def scan_packet(seq, stamp_ns, x, y, yaw, beams=360):
    """One LiDAR turn in the AMRL v1 format of repo A (flags: intensities + ROS time)."""
    lx, ly = x + 0.128 * math.cos(yaw), y + 0.128 * math.sin(yaw)        # lidar_x of the URDF
    ranges = [int(1000 * wall_distance(lx, ly, yaw + 2 * math.pi * i / beams)) for i in range(beams)]
    ranges = [r if 120 <= r <= 8000 else 0 for r in ranges]
    head = HEADER.pack(b"AMRL", 1, 3, 3, seq, stamp_ns, 0.2, 0.0, 2 * math.pi / beams, 0.12, 8.0,
                       beams, sum(map(bool, ranges)))
    return head + struct.pack(f"<{beams}H", *ranges) + bytes(200 if r else 0 for r in ranges)


class FakeEsp32(Node):
    def __init__(self):
        super().__init__("esp32_base")
        self.fault = self.declare_parameter("fault", "none").value
        self.laptop = self.declare_parameter("laptop_ip", "127.0.0.1").value
        direct = self.declare_parameter("direct_scan", False).value
        if self.fault not in FAULTS:
            raise SystemExit(f"fault must be one of {', '.join(FAULTS)}")
        reliable, best_effort = QoSProfile(depth=10), QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom_pub = self.create_publisher(Odometry, "odom", reliable)
        self.joint_pub = self.create_publisher(JointState, "joint_states", best_effort)
        self.tf_pub = self.create_publisher(TFMessage, "tf", reliable)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, best_effort)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 5) if direct else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.wheels, self.last_cmd, self.last, self.seq = [0.0, 0.0], 0.0, time.monotonic(), 0
        self.create_timer(1 / (6 if self.fault == "b" else 30), self.publish_state)
        self.create_timer(0.2, self.send_scan)
        self.get_logger().info("fake ESP32 is up: /odom /tf /joint_states /cmd_vel, LiDAR UDP 8889")

    def on_cmd(self, msg):
        self.v = max(-0.40, min(0.40, msg.linear.x))                     # MAX_LINEAR_VEL_MPS
        self.w = max(-3.0, min(3.0, msg.angular.z))                      # MAX_ANGULAR_VEL_RAD_S
        self.last_cmd = time.monotonic()

    def stamp(self):
        now = self.get_clock().now().nanoseconds
        return now + (2_000_000_000 if self.fault == "a" else 0)

    def publish_state(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        if now - self.last_cmd > CMD_TIMEOUT:
            self.v = self.w = 0.0                                        # same rule as the firmware
        self.x += self.v * math.cos(self.yaw + self.w * dt / 2) * dt
        self.y += self.v * math.sin(self.yaw + self.w * dt / 2) * dt
        self.yaw = math.remainder(self.yaw + self.w * dt, 2 * math.pi)
        speeds = [(self.v - self.w * SEPARATION / 2) / RADIUS, (self.v + self.w * SEPARATION / 2) / RADIUS]
        self.wheels = [p + s * dt for p, s in zip(self.wheels, speeds)]
        ns = self.stamp()

        odom = Odometry(child_frame_id="base_footprint")
        odom.header.frame_id = "odom"
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(ns, 10**9)
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(odom)

        joints = JointState(name=["left_wheel_joint", "right_wheel_joint"], position=self.wheels, velocity=speeds)
        joints.header.stamp = odom.header.stamp
        self.joint_pub.publish(joints)

        if self.fault != "c":
            tf = TransformStamped(child_frame_id="base_footprint")
            tf.header = odom.header
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_pub.publish(TFMessage(transforms=[tf]))

    def send_scan(self):
        self.seq += 1
        if self.fault == "d" and self.seq % 2:
            return
        if self.scan_pub:
            lx, ly = self.x + 0.128 * math.cos(self.yaw), self.y + 0.128 * math.sin(self.yaw)
            step = math.radians(1)
            scan = LaserScan(angle_max=359 * step, angle_increment=step, scan_time=0.2, range_min=0.12, range_max=8.0)
            scan.header.frame_id = "laser_frame"
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(self.stamp(), 10**9)
            scan.ranges = [r if 0.12 <= r <= 8.0 else math.inf
                           for r in (wall_distance(lx, ly, self.yaw + i * step) for i in range(360))]
            self.scan_pub.publish(scan)
            return
        self.sock.sendto(scan_packet(self.seq, self.stamp(), self.x, self.y, self.yaw), (self.laptop, 8889))


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeEsp32())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
