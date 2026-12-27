#!/usr/bin/env python3
"""Chapter 12: a simulated robot that lets the real nav2_amcl run without hardware or Gazebo.

It publishes /clock, /map, /scan and TF (odom -> base_footprint -> laser_frame) for the drive of
amcl_localization.py, activates the lifecycle node /amcl, then compares map -> odom with the true pose.
Terminal 1 (from the repo root, ROS 2 Humble sourced, package ros-humble-nav2-amcl installed):
    ros2 run nav2_amcl amcl --ros-args --params-file \
        _references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml \
        -p use_sim_time:=true
Terminal 2:
    python3 docs/scripts/amcl_fake_robot.py --stamp start
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).parent))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
T0 = 1000.0                      # /clock when the drive starts [s]


def stamp(t):
    return Time(nanoseconds=round((T0 + t) * 1e9)).to_msg()


def transform(parent, child, pose, t):
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, stamp(t)
    m.transform.translation.x, m.transform.translation.y = float(pose[0]), float(pose[1])
    m.transform.rotation.z, m.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    return m


def pose_of(translation, rotation):
    return translation.x, translation.y, 2 * math.atan2(rotation.z, rotation.w)


class FakeRobot(Node):
    def __init__(self, args):
        super().__init__("fake_robot")
        self.args = args
        path = c4.LAP if args.path == "lap" else c4.CIRCLE
        self.drive = c4.Drive(laps=args.laps, v_err=args.v_err, w_err=args.w_err, segments=path)
        x, y, yaw = args.start                                # where the robot really stands on the map
        self.drive.true = np.column_stack(c4.compose((x, y, math.radians(yaw)), tuple(self.drive.true.T)))
        self.scans = [(s, c3.to_ranges(p) if args.stamp == "deskewed" else np.hypot(p[:, 0], p[:, 1]))
                      for s, p in c4.scans(self.drive, args.stamp, seed=args.seed)]
        self.clock = self.create_publisher(Clock, "/clock", 10)
        self.tf = self.create_publisher(TFMessage, "/tf", 100)
        self.tf_static = self.create_publisher(TFMessage, "/tf_static", LATCHED)
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.map = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, LATCHED)
        self.create_subscription(ParticleCloud, "/particle_cloud", self.on_cloud, qos_profile_sensor_data)
        self.map_to_odom, self.tf_lead, self.poses, self.clouds, self.rows = None, [], [], [], []
        self.now = 0.0
        self.tf_static.publish(TFMessage(transforms=[transform("base_footprint", "laser_frame", c3.MOUNT, 0.0)]))
        self.map.publish(self.map_message())

    def map_message(self):
        occ = c4.grid_map()
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = "map", stamp(0.0)
        m.info.resolution, m.info.height, m.info.width = c4.RES, *occ.shape
        m.info.origin.position.x, m.info.origin.position.y = (q + self.args.shift_map for q in c4.ORIGIN)
        m.info.origin.orientation.w = 1.0
        m.data = (100 * occ.astype(np.int8)).ravel().tolist()
        return m

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == "map":
                self.map_to_odom = pose_of(t.transform.translation, t.transform.rotation)
                self.tf_lead.append(Time.from_msg(t.header.stamp).nanoseconds * 1e-9 - T0)

    def on_pose(self, m):
        self.poses.append((pose_of(m.pose.pose.position, m.pose.pose.orientation),
                           [m.pose.covariance[k] for k in (0, 7, 35)]))

    def on_cloud(self, m):
        self.clouds.append(np.array([(*pose_of(p.pose.position, p.pose.orientation), p.weight) for p in m.particles]))

    def call(self, kind, name, request):
        client = self.create_client(kind, name)
        if not client.wait_for_service(timeout_sec=20):
            raise SystemExit(f"{name} is not available: is amcl running?")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=20)
        return future.result()

    def tick(self, t):
        """Publish clock and odometry for time t, then let callbacks run for one period."""
        self.now = t
        self.clock.publish(Clock(clock=stamp(t)))
        self.tf.publish(TFMessage(transforms=[transform("odom", "base_footprint", self.drive.odom_at(max(t, 0.0)), t)]))
        end = self.wall + 1 / c3.ODOM_HZ / self.args.rate
        while (left := end - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=left)
        self.wall = end

    def run(self):
        for name in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            self.call(ChangeState, "/amcl/change_state", ChangeState.Request(transition=Transition(id=name)))
        self.wall, dt = time.monotonic(), 1 / c3.ODOM_HZ
        for k in range(-60, 0):                               # 2 s at rest: map, TF and clock settle
            self.tick(k * dt)
        if self.args.initialpose:                             # same message as "2D Pose Estimate" in RViz
            m = PoseWithCovarianceStamped()
            m.header.frame_id, m.header.stamp, m.pose.pose.orientation.w = "map", stamp(-dt), 1.0
            m.pose.covariance[0] = m.pose.covariance[7] = 0.25
            m.pose.covariance[35] = (math.pi / 12) ** 2
            self.initial.publish(m)
            self.tick(0.0)
        if self.args.unknown_start:
            self.call(Empty, "/reinitialize_global_localization", Empty.Request())
            self.wall = time.monotonic()
        k_scan = 0
        for k in range(len(self.drive.t)):
            self.tick(k * dt)
            while k_scan < len(self.scans) and (k_scan + 1) * c4.T + c4.LATENCY <= k * dt:
                t, ranges = self.scans[k_scan]
                if self.map_to_odom and k_scan:
                    est = c4.compose(self.map_to_odom, self.drive.odom_at(t))
                    true = self.drive.true_at(t)
                    self.rows.append((t, est[0] - true[0], est[1] - true[1], c4.wrap(est[2] - true[2])))
                self.scan.publish(self.scan_message(t, ranges))
                k_scan += 1
        return np.array(self.rows)

    def scan_message(self, t, ranges):
        m = LaserScan()
        m.header.frame_id, m.header.stamp = "laser_frame", stamp(t)
        m.angle_increment = 2 * math.pi / c3.N_BINS
        m.angle_max = m.angle_increment * (c3.N_BINS - 1)
        m.scan_time, m.range_min, m.range_max = c4.T, c3.RANGE_MIN, c3.RANGE_MAX
        m.ranges = ranges.tolist()
        return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stamp", choices=("start", "receive", "deskewed"), default="start")
    ap.add_argument("--path", choices=("lap", "circle"), default="lap", help="47 s lap or 16 s circle")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--rate", type=float, default=1.0, help="speed of /clock against real time")
    ap.add_argument("--v-err", type=float, default=0.02)
    ap.add_argument("--w-err", type=float, default=0.03)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--shift-map", type=float, default=0.0, help="add this to both map origins [m]")
    ap.add_argument("--start", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "DEG"),
                    help="true start pose on the map; amcl always assumes the origin")
    ap.add_argument("--initialpose", action="store_true", help="send the origin with the covariance used by RViz")
    ap.add_argument("--unknown-start", action="store_true", help="spread the particles over the whole map first")
    ap.add_argument("--save", help="write rows, poses and particle counts to this .npz file")
    args = ap.parse_args()
    rclpy.init()
    node = FakeRobot(args)
    try:
        r = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    if len(r) == 0:
        raise SystemExit("no map -> odom received")
    pos = np.hypot(r[:, 1], r[:, 2])
    skip = len(r) // 20
    print(f"{len(r)} scans, {len(node.poses)} filter updates, {np.mean([len(c) for c in node.clouds]):.0f} particles")
    print(f"position error rms {1e3 * np.sqrt(np.mean(pos[skip:]**2)):.1f} mm, max {1e3 * pos[skip:].max():.1f} mm, "
          f"mean ({1e3 * r[skip:, 1].mean():+.1f}, {1e3 * r[skip:, 2].mean():+.1f}) mm")
    print(f"heading error rms {np.degrees(np.sqrt(np.mean(r[skip:, 3]**2))):.2f} deg, "
          f"mean {np.degrees(r[skip:, 3].mean()):+.2f} deg")
    if args.save:
        np.savez(args.save, rows=r, poses=np.array([p for p, _ in node.poses]),
                 cov=np.array([c for _, c in node.poses]), n=np.array([len(c) for c in node.clouds]), lead=np.array(node.tf_lead),
                 cloud=np.array(node.clouds, dtype=object))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
