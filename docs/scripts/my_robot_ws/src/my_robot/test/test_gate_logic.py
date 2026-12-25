"""Runs without ROS: python3 -m pytest test   (or colcon test --packages-select my_robot)"""
import math

import pytest

from my_robot.gate_logic import clearance, limit_twist, speed_limit

SCAN = dict(angle_min=0.0, angle_increment=math.radians(1), range_min=0.12, range_max=8.0, half_width=0.16)


def scan(**rays):
    """360 empty rays, except the given ones: scan(r0=1.0) puts a return 1 m ahead."""
    ranges = [math.inf] * 360
    for name, r in rays.items():
        ranges[int(name[1:])] = r
    return ranges


@pytest.mark.parametrize("rays, expected", [
    ({}, math.inf),
    ({"r0": 1.0}, 1.0),
    ({"r180": 0.5}, math.inf),                              # behind the robot
    ({"r90": 0.5}, math.inf),                               # a wall at the side
    ({"r10": 0.5}, 0.5 * math.cos(math.radians(10))),       # y = 0.087 m: inside the corridor
    ({"r10": 1.0}, math.inf),                               # y = 0.174 m: beside it
    ({"r0": math.nan}, math.inf),
    ({"r0": -math.inf}, 0.0),                               # too close to measure: contact
    ({"r20": 0.05}, 0.0),
    ({"r180": 0.05}, math.inf),
])
def test_clearance(rays, expected):
    assert clearance(scan(**rays), **SCAN) == pytest.approx(expected)


@pytest.mark.parametrize("distance", [0.21, 0.3, 0.5, 1.0, 3.0])
def test_the_robot_stops_at_the_margin(distance):
    v = speed_limit(distance, margin=0.2, reaction=0.35, decel=0.5)
    assert v * 0.35 + v * v / (2 * 0.5) == pytest.approx(distance - 0.2)


def test_the_numbers_in_the_lesson():
    assert speed_limit(0.55, margin=0.25, reaction=0.35, decel=0.4) == pytest.approx(0.3695, abs=5e-4)
    assert speed_limit(0.55, margin=0.25, reaction=0.55, decel=0.4) == pytest.approx(0.3170, abs=5e-4)
    assert 0.4 * 0.55 + 0.4**2 / (2 * 0.4) + 0.25 == pytest.approx(0.67)       # where braking starts at full speed


def test_speed_limit_edges():
    assert speed_limit(0.1, 0.2, 0.35, 0.5) == 0.0
    assert speed_limit(math.inf, 0.2, 0.35, 0.5) == math.inf


def test_limit_twist():
    v, w = limit_twist(0.4, 1.0, 0.1)
    assert (v, w) == pytest.approx((0.1, 0.25)) and v / w == pytest.approx(0.4)    # same radius
    assert limit_twist(0.0, 1.0, 0.0) == (0.0, 1.0)         # turning away from the wall is allowed
    assert limit_twist(-0.2, 0.0, 0.0) == (-0.2, 0.0)       # so is backing off
