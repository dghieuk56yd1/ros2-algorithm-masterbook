"""The same robot is described in four files. These tests fail when two of them disagree."""
import ast
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
BRINGUP = SRC / "my_robot_bringup"


@pytest.fixture(scope="module", params=["none", "plugin", "control", "serial"])
def urdf(request):
    file = SRC / "my_robot_description" / "urdf" / "my_robot.urdf.xacro"
    try:
        out = subprocess.run(["xacro", str(file), f"drive:={request.param}"], capture_output=True, text=True, check=True)
    except FileNotFoundError:
        pytest.skip("xacro is not installed")
    return ET.fromstring(out.stdout)


def load(name):
    return yaml.safe_load((BRINGUP / "config" / name).read_text())


# --8<-- [start:inertia]
def test_every_inertia_belongs_to_a_real_body(urdf):
    for link in urdf.iter("link"):
        for i in link.iter("inertia"):
            x, y, z = (float(i.get(k)) for k in ("ixx", "iyy", "izz"))
            assert min(x, y, z) > 0, link.get("name")
            assert x + y > z and y + z > x and z + x > y, link.get("name")
# --8<-- [end:inertia]


# --8<-- [start:wheels]
def test_controller_and_body_agree_on_the_wheels(urdf):
    p = load("controllers.yaml")["diff_drive_controller"]["ros__parameters"]
    radius = float(urdf.find("link[@name='left_wheel']/visual/geometry/cylinder").get("radius"))
    y = [float(urdf.find(f"joint[@name='{s}_wheel_joint']/origin").get("xyz").split()[1]) for s in ("left", "right")]
    assert p["wheel_radius"] == pytest.approx(radius)
    assert p["wheel_separation"] == pytest.approx(y[0] - y[1])
# --8<-- [end:wheels]


def test_robot_does_not_tip_over(urdf):
    """The centre of mass lies between the wheels (x = 0) and the caster."""
    total = moment = 0.0
    for name, x in {"base_link": 0.0, "laser_frame": 0.128, "caster": 0.12, "left_wheel": 0.0, "right_wheel": 0.0}.items():
        inertial = urdf.find(f"link[@name='{name}']/inertial")
        m, o = float(inertial.find("mass").get("value")), inertial.find("origin")
        total += m
        moment += m * (x + (float(o.get("xyz").split()[0]) if o is not None else 0.0))
    assert 0.005 < moment / total < 0.115


# --8<-- [start:footprint]
@pytest.mark.parametrize("costmap", ["global_costmap", "local_costmap"])
def test_footprint_covers_body_and_wheels(costmap):
    corners = ast.literal_eval(load("nav2.yaml")[costmap][costmap]["ros__parameters"]["footprint"])
    xs, ys = zip(*corners)
    assert max(xs) >= 0.16 and min(xs) <= -0.12             # front and back of the body
    assert max(ys) >= 0.1245 and min(ys) <= -0.1245         # outer face of the wheels
# --8<-- [end:footprint]


def test_speeds_fit_into_each_other():
    nav = load("nav2.yaml")
    plan = nav["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"]
    smooth = nav["velocity_smoother"]["ros__parameters"]["max_velocity"][0]
    wheels = load("controllers.yaml")["diff_drive_controller"]["ros__parameters"]["linear.x"]["max_velocity"]
    assert plan <= smooth <= wheels
    assert math.isclose(nav["global_costmap"]["global_costmap"]["ros__parameters"]["resolution"], 0.05)
