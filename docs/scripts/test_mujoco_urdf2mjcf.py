"""Tests for mujoco_urdf2mjcf.py. Parts that read the original repos need _references/ and xacro."""
import math
import pathlib
import re
import subprocess
import sys

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
import mujoco_urdf2mjcf as u  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
REFS = HERE.parents[1] / "_references"
ARM = REFS / "esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro"
AMR = REFS / "esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description"
AGV = REFS / "sorting-robot-sim/models/robot/robot.xml"


def real_arm(tmp_path):
    xacro = pytest.importorskip("xacro")
    if not ARM.exists():
        pytest.skip("no _references")
    text = re.sub(r"<xacro:include.*?/>|<xacro:arm_ros2_control.*?/>", "", ARM.read_text())
    (tmp_path / "arm.xacro").write_text(text)
    return xacro.process_file(str(tmp_path / "arm.xacro")).toxml()


def real_amr(meshes="false"):
    xacro = pytest.importorskip("xacro")
    if not AMR.exists():
        pytest.skip("no _references")
    return xacro.process_file(str(AMR / "urdf/amr_3wd.urdf.xacro"), mappings={"use_meshes": meshes}).toxml()


def test_state_sizes():
    nq, nv, right, naive = u.spaces()
    assert (nq, nv) == (7, 6)
    assert right[3:5] == pytest.approx([math.cos(0.5), math.sin(0.5)])
    assert np.linalg.norm(naive[3:]) == pytest.approx(math.sqrt(2))


def test_shape_inertia_matches_the_mujoco_compiler():
    import xml.etree.ElementTree as ET
    for text, size in (('<box size="0.1 0.2 0.3"/>', 'type="box" size="0.05 0.1 0.15"'),
                       ('<cylinder radius="0.02" length="0.04"/>', 'type="cylinder" size="0.02 0.02"'),
                       ('<sphere radius="0.05"/>', 'type="sphere" size="0.05"')):
        mine = u.shape_inertia(ET.fromstring(f"<geometry>{text}</geometry>"), 0.7)
        m = mujoco.MjModel.from_xml_string(f'<mujoco><worldbody><body><freejoint/><geom {size} mass="0.7"/></body></worldbody></mujoco>')
        assert sorted(m.body_inertia[1]) == pytest.approx(sorted(mine))
    assert u.inertia_box(0.7, u.shape_inertia(ET.fromstring('<g><box size="0.1 0.2 0.3"/></g>'), 0.7)) == pytest.approx([0.1, 0.2, 0.3])


def test_audit_numbers():
    found = {name: text for name, _, text in u.audit(u.arm_urdf())}
    assert set(found) == {"base_link", "link3", "link5"} and found["link3"].startswith("12.8")
    assert u.inertia_box(0.0334, [1e-4] * 3)[0] == pytest.approx(0.134, abs=5e-4)
    bad = u.arm_urdf().replace('ixx="0.0001" iyy="0.0001" izz="0.0001"', 'ixx="0.0001" iyy="0.0001" izz="0.0003"', 2)
    assert "triangle" in " ".join(t for _, _, t in u.audit(bad))


def test_compiler_rejects_or_hides_a_broken_inertia():
    bad = u.arm_urdf().replace('mass value="0.095"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0001"',
                               'mass value="0.095"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0003"', 1)
    with pytest.raises(ValueError, match="A \\+ B >= C"):
        u.convert(bad).compile()
    m = u.convert(bad, balanceinertia="true").compile()
    assert m.body("link1").inertia == pytest.approx([5e-4 / 3] * 3)


def test_plain_import_drops_the_frames():
    m = mujoco.MjModel.from_xml_string(u.arm_urdf())
    assert m.nu == 0 and mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "tool0") < 0
    assert u.lost_links(u.arm_urdf(), m) == ["base_link", "tool0", "camera_link", "camera_optical_frame", "ultrasonic_link"]
    assert m.jnt_actfrcrange[0] == pytest.approx([-0.9, 0.9])


def test_conversion_keeps_the_kinematics():
    urdf = u.arm_urdf()
    m = u.convert(urdf, joints=u.ARM_JOINTS).compile()
    assert u.lost_links(urdf, m) == [] and m.nu == 6
    assert max(u.worst_fk_error(urdf, m)) < 1e-12
    again = mujoco.MjModel.from_xml_string(_saved(urdf))
    assert max(u.worst_fk_error(urdf, again)) < 1e-6


def _saved(urdf):
    spec = u.convert(urdf, joints=u.ARM_JOINTS)
    spec.compile()
    return spec.to_xml()


def test_armature_conditions_the_mass_matrix():
    def cond(joints):
        m = u.convert(u.arm_urdf(), joints=joints).compile()
        d, full = mujoco.MjData(m), np.zeros((m.nv, m.nv))
        mujoco.mj_forward(m, d)
        mujoco.mj_fullM(m, d, full)
        return np.linalg.cond(full)
    assert cond(None) > 20 * cond(u.ARM_JOINTS)


def test_real_arm(tmp_path):
    urdf = real_arm(tmp_path)
    m = u.convert(urdf, joints=u.ARM_JOINTS).compile()
    assert u.lost_links(urdf, m) == [] and max(u.worst_fk_error(urdf, m)) < 1e-12
    own = u.convert(u.arm_urdf(), joints=u.ARM_JOINTS).compile()
    assert own.body_mass == pytest.approx(m.body_mass) and own.body_ipos == pytest.approx(m.body_ipos)
    assert own.jnt_range == pytest.approx(m.jnt_range) and own.body_inertia == pytest.approx(m.body_inertia)
    for name in ("tool0", "camera_link", "camera_optical_frame", "ultrasonic_link"):
        assert own.site(name).pos == pytest.approx(m.site(name).pos, abs=1e-9)
        assert abs(own.site(name).quat @ m.site(name).quat) == pytest.approx(1)


def test_real_amr_needs_a_free_joint_and_a_mesh_directory():
    urdf = real_amr()
    assert list(u.audit(urdf)) == []
    fused = mujoco.MjModel.from_xml_string(urdf)
    assert fused.nq == 2 and fused.body_mass.sum() == pytest.approx(0.104)
    m = u.convert(urdf, free=True).compile()
    assert m.nq == 9 and m.body_mass.sum() == pytest.approx(1.234) and u.lost_links(urdf, m) == []
    meshes = real_amr("true")
    for bad in ({}, {"meshdir": str(AMR / "meshes")}, {"meshdr": str(AMR / "meshes"), "strippath": "true"}):
        with pytest.raises(ValueError, match="opening file"):
            u.convert(meshes, free=True, **bad).compile()
    m = u.convert(meshes, free=True, meshdir=str(AMR / "meshes"), strippath="true").compile()
    assert m.nmesh == 3 and m.body_mass.sum() == pytest.approx(1.234)
    assert all(m.geom_contype[m.geom_type == mujoco.mjtGeom.mjGEOM_MESH] == 0)


def test_agv_of_repo_b():
    if not AGV.exists():
        pytest.skip("no _references")
    m = mujoco.MjModel.from_xml_path(str(AGV))
    assert (m.nq, m.nv, m.nu, m.na, m.nsensordata) == (12, 11, 3, 1, 18)
    assert m.body_mass.sum() == pytest.approx(35.55)
    gaps = []
    for solref in (0.02, 0.008):
        spec = mujoco.MjSpec.from_file(str(AGV))
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1])
        spec.equalities[0].solref = [solref, 1]
        m = spec.compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        tray, tip = m.body("tray").id, m.site("rod_tip").id
        local = d.xmat[tray].reshape(3, 3).T @ (d.site_xpos[tip] - d.xpos[tray])
        d.actuator("cyl").ctrl[0] = 6e5
        while d.time < 3:
            mujoco.mj_step(m, d)
        gaps.append(np.linalg.norm(d.site_xpos[tip] - d.xpos[tray] - d.xmat[tray].reshape(3, 3) @ local))
    assert gaps == pytest.approx([0.0117, 0.0024], abs=1e-4)


def test_coast():
    assert u.coast() == pytest.approx([10] * 3)
    assert u.coast(damping=0.01) == pytest.approx([10 * math.exp(-10 * t) for t in (0.05, 0.1, 0.2)], rel=6e-3)
    assert u.coast(frictionloss=0.05)[:2] == pytest.approx([7.5, 5.0], rel=2e-3)
    assert u.coast(armature=1e-3, damping=0.01) == pytest.approx([10 * math.exp(-5 * t) for t in (0.05, 0.1, 0.2)], rel=6e-3)


def test_mimic():
    left, right = u.squeeze("tendon")
    assert right - left > 40 and (left + right) / 2 == pytest.approx(20, abs=2)
    left, right = u.squeeze("equality")
    assert abs(left - right) < 0.3


def test_closed_loop():
    soft, hard = u.lift_tray("0.02 1", 300), u.lift_tray("0.004 1", 300)
    assert soft[2] == pytest.approx(11.6, abs=0.2) and hard[2] == pytest.approx(0.65, abs=0.03)
    assert soft[1] == pytest.approx(229, abs=2) and hard[1] == pytest.approx(299, abs=2)


def test_convex_hull_closes_the_bin():
    v, f = u.bin_mesh()
    assert u.mesh_volume(v, f) == pytest.approx(0.2 * 0.2 * 0.1 - 0.18 * 0.18 * 0.09)
    masses = {i: u.drop_into_bin([(v, f)], i) for i in ("convex", "exact")}
    assert masses["convex"] == pytest.approx((0.12, 4.0), abs=1e-3)
    assert masses["exact"] == pytest.approx((0.12, 1.084), abs=1e-3)
    assert u.drop_into_bin(u.bin_as_boxes()) == pytest.approx((0.03, 1.084), abs=1e-3)


def test_coacd():
    pytest.importorskip("coacd")
    height, mass = u.drop_into_bin(u.bin_by_coacd())
    assert height == pytest.approx(0.03, abs=2e-3) and mass == pytest.approx(1.084, rel=0.05)


def test_actuators():
    q, v, c = 0.3, 0.5, 0.4
    assert u.actuator_force('<motor joint="j" gear="20"/>', q, v, c) == pytest.approx(0.4)
    servo = 10 * (c - q) - 0.3 * v
    assert u.actuator_force('<position joint="j" kp="10" kv="0.3"/>', q, v, c) == pytest.approx(servo)
    assert u.actuator_force('<general joint="j" gainprm="10" biastype="affine" biasprm="0 -10 -0.3"/>', q, v, c) == pytest.approx(servo)
    assert u.actuator_force('<velocity joint="j" kv="0.3"/>', q, v, c) == pytest.approx(0.3 * (c - v))
    for kp in (10, 50):
        e = u.hold_error(kp)
        assert kp * e == pytest.approx(0.2 * 9.81 * 0.15 * math.cos(e), rel=1e-3)


def test_sensors():
    still, moving = u.read_sensors(0), u.read_sensors(5)
    assert still["accel"] == pytest.approx([0, 0, 9.81]) and moving["accel"] == pytest.approx([2, 0, 9.81])
    assert moving["range"] == pytest.approx([0.9])
    assert moving["force"] == pytest.approx([1.0, 0, 4.905]) and moving["torque"] == pytest.approx([0, 0.1, 0])


def test_command_line(tmp_path):
    (tmp_path / "arm.urdf").write_text(u.arm_urdf())
    run = subprocess.run([sys.executable, str(HERE / "mujoco_urdf2mjcf.py"), "--urdf", str(tmp_path / "arm.urdf"),
                          "--out", str(tmp_path / "arm.xml")], capture_output=True, text=True)
    assert run.returncode == 0 and "lost links: []" in run.stderr
    assert mujoco.MjModel.from_xml_path(str(tmp_path / "arm.xml")).njnt == 6
