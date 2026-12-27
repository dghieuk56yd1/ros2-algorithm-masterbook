"""The arm as a program sees it: one tree, true lengths, masses and limits that can exist."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

xacro = pytest.importorskip("xacro")
HERE = Path(__file__).parents[1]


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(xacro.process_file(str(HERE / "urdf" / "my_arm.urdf.xacro")).toxml())


def xyz(joint):
    return [float(v) for v in joint.find("origin").get("xyz", "0 0 0").split()]


def test_it_is_one_tree_that_starts_at_world(robot):
    links, children = {x.get("name") for x in robot.findall("link")}, [j.find("child").get("link") for j in robot.findall("joint")]
    assert len(children) == len(set(children)) and links - set(children) == {"world"}


def test_standing_straight_up_the_tool_is_at_0_4425_m(robot):
    joints = {j.get("name"): j for j in robot.findall("joint")}
    assert sum(xyz(joints[n])[2] for n in ("joint1", "joint2", "joint3", "joint4", "joint5", "tool_mount")) == pytest.approx(0.4425)


def test_every_inertia_belongs_to_a_body_that_can_exist(robot):
    for link in robot.findall("link"):
        if link.find("inertial") is None:
            continue
        m, i = float(link.find("inertial/mass").get("value")), link.find("inertial/inertia")
        a, b, c = sorted(float(i.get(k)) for k in ("ixx", "iyy", "izz"))
        assert m > 0 and a > 0 and a + b >= c * (1 - 1e-9), link.get("name")
        assert math.sqrt(c / m) < 0.10, link.get("name")                          # radius of gyration: no link is longer than 0.12 m


def test_every_controller_joint_exists_and_has_a_limit(robot):
    config = yaml.safe_load((HERE / "config" / "arm_controllers.yaml").read_text())
    names = config["arm_controller"]["ros__parameters"]["joints"] + [config["gripper_controller"]["ros__parameters"]["joint"]]
    limits = {j.get("name"): j.find("limit") for j in robot.findall("joint")}
    driven = {j.get("name") for j in robot.findall("ros2_control/joint")}
    for n in names:
        assert n in driven and float(limits[n].get("lower")) < float(limits[n].get("upper")), n
