"""The SRDF, the two controller files and the limits must speak of the same joints as the URDF. MoveIt itself is not needed."""
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

xacro = pytest.importorskip("xacro")
HERE = Path(__file__).parents[1]
ARM = HERE.parent / "my_arm_description"


def load(name):
    return yaml.safe_load((HERE / "config" / name).read_text())


@pytest.fixture(scope="module")
def urdf():
    return ET.fromstring(xacro.process_file(str(ARM / "urdf" / "my_arm.urdf.xacro")).toxml())


@pytest.fixture(scope="module")
def srdf():
    return ET.parse(HERE / "config" / "my_arm.srdf").getroot()


def test_the_srdf_only_names_what_exists(urdf, srdf):
    links, joints = {x.get("name") for x in urdf.findall("link")}, {j.get("name"): j for j in urdf.findall("joint")}
    for pair in srdf.findall("disable_collisions"):
        assert {pair.get("link1"), pair.get("link2")} <= links
    for state in srdf.findall("group_state"):
        for j in state:
            limit = joints[j.get("name")].find("limit")
            assert float(limit.get("lower")) <= float(j.get("value")) <= float(limit.get("upper")), state.get("name")


def test_moveit_sends_to_controllers_that_exist_with_the_same_joints():
    real = yaml.safe_load((ARM / "config" / "arm_controllers.yaml").read_text())
    manager = load("moveit_controllers.yaml")["moveit_simple_controller_manager"]
    assert manager["arm_controller"]["joints"] == real["arm_controller"]["ros__parameters"]["joints"]
    assert manager["gripper_controller"]["joints"] == [real["gripper_controller"]["ros__parameters"]["joint"]]
    assert set(manager["controller_names"]) <= set(real["controller_manager"]["ros__parameters"])


def test_every_moving_joint_has_an_acceleration_limit(urdf):
    limits = load("joint_limits.yaml")["joint_limits"]
    for joint in urdf.findall("joint"):
        if joint.get("type") == "fixed" or joint.find("mimic") is not None:
            continue
        x = limits[joint.get("name")]
        assert x["has_acceleration_limits"] and x["max_acceleration"] > 0
        assert x["max_velocity"] <= float(joint.find("limit").get("velocity"))
