"""Runs the real nodes inside pytest, on their own ROS domain. Skipped where ROS 2 is not installed."""
import math
import os
import time

import pytest

rclpy = pytest.importorskip("rclpy")
os.environ["ROS_DOMAIN_ID"] = "84"                          # never talk to a robot by accident
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402

from my_robot.safety_gate import SafetyGate  # noqa: E402
from my_robot.stuck_detector import StuckDetector  # noqa: E402


# --8<-- [start:world]
class World(Node):
    """Everything around the node under test: it sends commands and scans, and keeps the answers."""

    def __init__(self):
        super().__init__("world")
        self.v, self.w, self.wall, self.x = None, 0.0, None, 0.0            # None: send nothing
        self.out, self.stuck, self.wheels = None, None, True
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_in", 1)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 5)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_out, 10)
        self.create_subscription(Bool, "stuck_detector/stuck", lambda m: setattr(self, "stuck", m.data), 10)
        self.create_timer(0.02, self.step)

    def on_out(self, msg):
        self.out = msg.linear.x, msg.angular.z

    def step(self):
        if self.v is not None:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = self.v, self.w
            self.cmd_pub.publish(cmd)
        if self.wall is not None:
            self.scan_pub.publish(LaserScan(angle_increment=math.radians(1), range_min=0.12, range_max=8.0,
                                            ranges=[self.wall] + [math.inf] * 359))
        odom = Odometry()
        if self.out and self.wheels:
            odom.twist.twist.linear.x = self.out[0]
            self.x += self.out[0] * 0.02
        odom.pose.pose.position.x = self.x
        self.odom_pub.publish(odom)
# --8<-- [end:world]


# --8<-- [start:fixture]
@pytest.fixture
def ros():
    """Yields (world, add, until): a running world, a way to add nodes, a way to wait for a condition."""
    rclpy.init()
    executor, world, nodes = MultiThreadedExecutor(num_threads=4), World(), []

    def add(node):
        nodes.append(node)
        executor.add_node(node)
        return node

    def until(condition, timeout=5.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        return condition()

    add(world)
    yield world, add, until
    executor.shutdown(timeout_sec=1.0)
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()
# --8<-- [end:fixture]


# --8<-- [start:gate]
def test_gate_opens_slows_and_closes(ros):
    world, add, until = ros
    add(SafetyGate())
    assert until(lambda: world.out == (0.0, 0.0))           # nothing known yet: stop

    world.v, world.w, world.wall = 0.3, 0.6, 5.0
    assert until(lambda: world.out == (0.3, 0.6))           # free road: unchanged

    world.wall = 0.35                                       # 0.15 m free
    assert until(lambda: 0.1 < world.out[0] < 0.25)
    assert world.out[1] / world.out[0] == pytest.approx(2)  # still the same arc

    world.wall = None                                       # the LiDAR dies
    assert until(lambda: world.out == (0.0, 0.0))
# --8<-- [end:gate]


def test_gate_stops_when_the_driver_goes_silent(ros):
    world, add, until = ros
    add(SafetyGate())
    world.v, world.wall = 0.3, 5.0
    assert until(lambda: world.out == (0.3, 0.0))
    world.v = None
    start = time.monotonic()
    assert until(lambda: world.out == (0.0, 0.0))
    assert 0.3 < time.monotonic() - start < 1.0


def test_gate_ignores_nan_and_guards_its_parameters(ros):
    world, add, until = ros
    gate = add(SafetyGate())
    world.v, world.wall = 0.3, 5.0
    assert until(lambda: world.out == (0.3, 0.0))
    world.v = math.nan
    assert until(lambda: world.out == (0.0, 0.0))           # as if the driver had gone silent

    def set_margin(value):
        return gate.set_parameters([Parameter("margin", value=value)])[0]

    assert not set_margin(math.nan).successful and not set_margin(9.0).successful      # outside the range
    assert set_margin(0.5).successful and gate.p["margin"] == 0.5
    world.v, world.wall = 0.3, 0.6                          # 0.1 m free: slowed down
    assert until(lambda: 0 < world.out[0] < 0.3)
    assert set_margin(0.1).reason == "not while an obstacle is near" and gate.p["margin"] == 0.5


def test_gate_hold_service(ros):
    world, add, until = ros
    add(SafetyGate())
    world.v, world.wall = 0.3, 5.0
    assert until(lambda: world.out == (0.3, 0.0))
    client = world.create_client(SetBool, "safety_gate/hold")
    assert until(client.service_is_ready)
    for hold, expected in (True, (0.0, 0.0)), (False, (0.3, 0.0)):
        future = client.call_async(SetBool.Request(data=hold))
        assert until(future.done) and future.result().success
        assert until(lambda: world.out == expected)


def test_stuck_detector(ros):
    world, add, until = ros
    add(StuckDetector()), add(SafetyGate())
    world.v, world.wall = 0.3, 5.0
    assert until(lambda: world.x > 0.1) and not world.stuck
    world.wheels = False                                    # the motors no longer turn the robot
    assert until(lambda: world.stuck)
    world.wheels = True
    assert until(lambda: not world.stuck)


@pytest.fixture
def drive(ros):
    """Yields (world, until, send): the action server behind the gate, and a function that sends a goal."""
    pytest.importorskip("my_robot_interfaces", reason="build the workspace and source install/setup.bash")
    from my_robot_interfaces.action import DriveDistance
    from rclpy.action import ActionClient

    from my_robot.drive_distance import DriveDistanceServer
    world, add, until = ros
    add(SafetyGate()), add(DriveDistanceServer())
    world.wall = 5.0
    client = ActionClient(world, DriveDistance, "drive_distance")
    assert until(client.server_is_ready) and until(lambda: world.out is not None)

    def send(distance, speed):
        future = client.send_goal_async(DriveDistance.Goal(distance=distance, speed=speed))
        assert until(future.done)
        return future.result()

    until(lambda: False, timeout=0.3)                       # let the server see the odometry
    yield world, until, send
    client.destroy()


def finish(until, handle, timeout=8.0):
    future = handle.get_result_async()
    assert until(future.done, timeout)
    return future.result().status, future.result().result.travelled


SUCCEEDED, CANCELED, ABORTED = 4, 5, 6                      # action_msgs/msg/GoalStatus


def test_action_reaches_the_goal(drive):
    world, until, send = drive
    status, travelled = finish(until, send(0.2, 0.3))
    assert status == SUCCEEDED and travelled == pytest.approx(0.2, abs=0.02)
    status, travelled = finish(until, send(-0.2, 0.3))
    assert status == SUCCEEDED and abs(world.x) < 0.04


def test_action_says_no_and_can_be_cancelled(drive):
    world, until, send = drive
    assert not send(1.0, 2.0).accepted                      # faster than the robot
    assert not send(math.nan, 0.2).accepted
    handle = send(5.0, 0.2)
    assert handle.accepted and not send(1.0, 0.2).accepted  # one goal at a time
    assert until(lambda: world.x > 0.05)
    until(handle.cancel_goal_async().done)
    status, travelled = finish(until, handle)
    assert status == CANCELED and 0.05 < travelled < 1.0
    assert until(lambda: world.out == (0.0, 0.0))


def test_action_gives_up_in_front_of_a_wall(drive):
    world, until, send = drive
    world.wall = 0.2                                        # the gate allows no forward speed
    status, travelled = finish(until, send(1.0, 0.2))
    assert status == ABORTED and travelled < 0.02
