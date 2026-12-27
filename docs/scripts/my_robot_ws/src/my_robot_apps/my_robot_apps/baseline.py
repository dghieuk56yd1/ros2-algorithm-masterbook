"""Drives the same trips again and again and writes one line of numbers for each: the figures that later changes are compared with.

    ros2 run my_robot_apps baseline --ros-args -p use_sim_time:=true -p rounds:=3 -p file:=baseline.csv
"""
import csv
import math
import statistics
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from my_robot_apps.patrol import pose

FIELDS = ("round", "goal", "result", "seconds", "metres", "closest", "jerkiness", "recoveries")


# --8<-- [start:meter]
class Meter:
    """Sums up one trip from /odom, /scan and /cmd_vel."""

    def __init__(self):
        self.metres, self.closest, self.last, self.turns = 0.0, math.inf, None, []

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last:
            self.metres += math.dist(self.last, (p.x, p.y))
        self.last = (p.x, p.y)

    def on_scan(self, msg):
        self.closest = min([self.closest] + [r for r in msg.ranges if msg.range_min < r < msg.range_max])

    def on_cmd(self, msg):
        self.turns.append(msg.angular.z)

    def jerkiness(self):
        """Mean change of the turning command from one message to the next [rad/s]: 0 is smooth."""
        return statistics.fmean(abs(b - a) for a, b in zip(self.turns, self.turns[1:])) if len(self.turns) > 1 else 0.0
# --8<-- [end:meter]


def summary(rows):
    """Median and extremes of the trips that arrived, and how many did."""
    good = [r for r in rows if r["result"] == "SUCCEEDED"]
    out = [f"{len(good)}/{len(rows)} arrived"]
    for key in ("seconds", "metres", "closest", "jerkiness"):
        v = [r[key] for r in good]
        if v:
            out.append(f"{key} {statistics.median(v):.2f} ({min(v):.2f} to {max(v):.2f})")
    return ", ".join(out)


# --8<-- [start:main]
def main():
    rclpy.init()
    nav = BasicNavigator("baseline")
    rounds = nav.declare_parameter("rounds", 3).value
    limit = nav.declare_parameter("limit", 90.0).value                          # s for one trip
    file = Path(nav.declare_parameter("file", "baseline.csv").value)
    spots = yaml.safe_load((Path(get_package_share_directory("my_robot_apps")) / "config" / "spots.yaml").read_text())
    names = nav.declare_parameter("route", list(spots)).value
    meter = Meter()
    nav.create_subscription(Odometry, "odom", lambda m: meter.on_odom(m), qos_profile_sensor_data)
    nav.create_subscription(LaserScan, "scan", lambda m: meter.on_scan(m), qos_profile_sensor_data)
    nav.create_subscription(Twist, "cmd_vel", lambda m: meter.on_cmd(m), 10)
    nav.waitUntilNav2Active()
    rows = []
    with file.open("w", newline="") as f:
        table = csv.DictWriter(f, FIELDS)
        table.writeheader()
        for k in range(rounds):
            for name in names:
                meter = Meter()
                start = nav.get_clock().now()
                seconds = lambda: (nav.get_clock().now() - start).nanoseconds / 1e9          # noqa: E731, B023
                sent = nav.goToPose(pose(nav, *spots[name]))
                while sent and not nav.isTaskComplete():
                    if seconds() > limit:
                        nav.cancelTask()
                result = nav.getResult() if sent else TaskResult.FAILED
                feedback = nav.getFeedback()
                rows.append({"round": k + 1, "goal": name, "result": result.name, "seconds": round(seconds(), 2),
                             "metres": round(meter.metres, 3), "closest": round(meter.closest, 3), "jerkiness": round(meter.jerkiness(), 4),
                             "recoveries": feedback.number_of_recoveries if feedback else 0})
                table.writerow(rows[-1])
                f.flush()                                                        # a crash must not cost the trips already made
                nav.info(" ".join(f"{a}={b}" for a, b in rows[-1].items()))
    nav.info(summary(rows))
    rclpy.try_shutdown()
# --8<-- [end:main]


if __name__ == "__main__":
    main()
